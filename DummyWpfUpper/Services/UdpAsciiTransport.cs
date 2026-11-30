using System.Net;
using System.Net.Sockets;
using System.Text;

namespace DummyWpfUpper.Services;

/// <summary>
/// UDP 客户端 ASCII 传输层，使用请求-应答方式模拟串口交互。
/// </summary>
public sealed class UdpAsciiTransport : IAsciiTransport
{
    private readonly object _sync = new();
    private UdpClient? _client;
    private IPEndPoint _remote = new(IPAddress.Any, 0);
    private string _host = string.Empty;
    private int _port;

    public bool IsOpen
    {
        get { lock (_sync) return _client is not null; }
    }

    public string DisplayName
    {
        get { lock (_sync) return _client is not null ? $"UDP {_host}:{_port}" : "UDP"; }
    }

    public void ConfigureBaudRate(int baudRate)
    {
        // UDP 无波特率概念。
    }

    public void Open(string target)
    {
        (string host, int port) = NetworkEndpoint.Parse(target);

        lock (_sync)
        {
            if (_client is not null)
                throw new InvalidOperationException("UDP 已连接");

            var client = new UdpClient();
            try
            {
                client.Connect(host, port);
                client.Client.ReceiveTimeout = 200;
                client.Client.SendTimeout = 300;

                _client = client;
                _host = host;
                _port = port;
                DrainLocked();
            }
            catch
            {
                client.Dispose();
                throw;
            }
        }
    }

    public void Close()
    {
        lock (_sync)
        {
            _client?.Dispose();
            _client = null;
            _host = string.Empty;
            _port = 0;
        }
    }

    public string SendAndWait(string command, int timeoutMs, Func<string, bool>? accept = null)
    {
        lock (_sync)
        {
            UdpClient client = _client ?? throw new InvalidOperationException("UDP 未连接");
            DrainLocked();

            byte[] payload = Encoding.ASCII.GetBytes(command + "\r\n");
            client.Send(payload, payload.Length);

            DateTime deadline = DateTime.UtcNow.AddMilliseconds(timeoutMs);
            while (DateTime.UtcNow < deadline)
            {
                int remaining = (int)Math.Max(1, (deadline - DateTime.UtcNow).TotalMilliseconds);
                client.Client.ReceiveTimeout = Math.Min(remaining, 200);

                byte[] data;
                try
                {
                    IPEndPoint from = _remote;
                    data = client.Receive(ref from);
                }
                catch (SocketException ex) when (ex.SocketErrorCode == SocketError.TimedOut)
                {
                    continue;
                }

                foreach (string raw in Encoding.ASCII.GetString(data).Split('\n'))
                {
                    string line = raw.Trim();
                    if (line.Length == 0)
                        continue;
                    if (accept is null || accept(line))
                        return line;
                }
            }

            throw new TimeoutException($"等待 UDP 应答超时: {command}");
        }
    }

    private void DrainLocked()
    {
        if (_client is null)
            return;

        try
        {
            while (_client.Available > 0)
            {
                IPEndPoint from = _remote;
                _client.Receive(ref from);
            }
        }
        catch (SocketException ex) when (ex.SocketErrorCode == SocketError.TimedOut)
        {
            // 没有待处理数据包。
        }
    }

    public void Dispose() => Close();
}
