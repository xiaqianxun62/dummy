using System.Net;
using System.Net.Sockets;
using System.Text;

namespace DummyWpfUpper.Services;

/// <summary>
/// UDP 服务端 ASCII 传输层：监听本地端口，记录第一个数据包的发送方作为下位机地址。
/// </summary>
public sealed class UdpServerAsciiTransport : IAsciiTransport
{
    private readonly object _sync = new();
    private UdpClient? _client;
    private IPEndPoint _remote = new(IPAddress.None, 0);
    private string _host = string.Empty;
    private int _port;

    public bool IsOpen
    {
        get { lock (_sync) return _client is not null; }
    }

    public string DisplayName
    {
        get { lock (_sync) return _client is not null ? $"UDP 服务端 {_host}:{_port}" : "UDP 服务端"; }
    }

    public void ConfigureBaudRate(int baudRate)
    {
        // UDP 无波特率概念。
    }

    public void Open(string target)
    {
        (string host, int port) = NetworkEndpoint.Parse(target);
        IPAddress address = NetworkEndpoint.ResolveBindAddress(host);

        lock (_sync)
        {
            if (_client is not null)
                throw new InvalidOperationException("UDP 服务端已启动");

            var client = new UdpClient(new IPEndPoint(address, port));
            client.Client.ReceiveTimeout = 200;
            client.Client.SendTimeout = 300;

            _client = client;
            _remote = new IPEndPoint(IPAddress.None, 0);
            _host = host;
            _port = port;
        }
    }

    public void Close()
    {
        lock (_sync)
        {
            _client?.Dispose();
            _client = null;
            _remote = new IPEndPoint(IPAddress.None, 0);
            _host = string.Empty;
            _port = 0;
        }
    }

    public string SendAndWait(string command, int timeoutMs, Func<string, bool>? accept = null)
    {
        UdpClient client;
        lock (_sync)
            client = _client ?? throw new InvalidOperationException("UDP 服务端未启动");

        Drain(client);

        DateTime discoverDeadline = DateTime.UtcNow.AddMilliseconds(timeoutMs);
        while (!HasRemote(CurrentRemote) && DateTime.UtcNow < discoverDeadline)
        {
            int remaining = (int)Math.Max(1, (discoverDeadline - DateTime.UtcNow).TotalMilliseconds);
            client.Client.ReceiveTimeout = Math.Min(remaining, 200);

            IPEndPoint from = CurrentRemote;
            try
            {
                byte[] hello = client.Receive(ref from);
                RememberRemote(from);
                _ = hello;
            }
            catch (SocketException ex) when (ex.SocketErrorCode == SocketError.TimedOut)
            {
                continue;
            }
        }

        IPEndPoint remote = CurrentRemote;
        if (!HasRemote(remote))
            throw new TimeoutException($"等待 UDP 客户端首包超时: {command}");

        byte[] payload = Encoding.ASCII.GetBytes(command + "\r\n");
        client.Send(payload, payload.Length, remote);

        DateTime deadline = DateTime.UtcNow.AddMilliseconds(timeoutMs);
        while (DateTime.UtcNow < deadline)
        {
            int remaining = (int)Math.Max(1, (deadline - DateTime.UtcNow).TotalMilliseconds);
            client.Client.ReceiveTimeout = Math.Min(remaining, 200);

            IPEndPoint from = CurrentRemote;
            byte[] data;
            try
            {
                data = client.Receive(ref from);
            }
            catch (SocketException ex) when (ex.SocketErrorCode == SocketError.TimedOut)
            {
                continue;
            }

            RememberRemote(from);
            foreach (string raw in Encoding.ASCII.GetString(data).Split('\n'))
            {
                string line = raw.Trim();
                if (line.Length == 0)
                    continue;
                if (accept is null || accept(line))
                    return line;
            }
        }

        throw new TimeoutException($"等待 UDP 客户端应答超时: {command}");
    }

    private IPEndPoint CurrentRemote
    {
        get { lock (_sync) return _remote; }
    }

    private void RememberRemote(IPEndPoint from)
    {
        if (!HasRemote(from))
            return;

        lock (_sync)
            _remote = from;
    }

    private void Drain(UdpClient client)
    {
        while (client.Available > 0)
        {
            IPEndPoint from = CurrentRemote;
            try
            {
                byte[] data = client.Receive(ref from);
                RememberRemote(from);
                _ = data;
            }
            catch (SocketException)
            {
                break;
            }
        }
    }

    private static bool HasRemote(IPEndPoint endpoint)
    {
        return endpoint.Port > 0
               && !Equals(endpoint.Address, IPAddress.None)
               && !Equals(endpoint.Address, IPAddress.Any);
    }

    public void Dispose() => Close();
}
