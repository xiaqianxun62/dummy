using System.IO;
using System.Net.Sockets;
using System.Text;

namespace DummyWpfUpper.Services;

/// <summary>
/// TCP 客户端 ASCII 传输层，使用与串口相同的行协议。
/// </summary>
public sealed class TcpAsciiTransport : IAsciiTransport
{
    private const int MaxLineLength = 4096;
    private const int ConnectTimeoutMs = 3000;

    private readonly object _sync = new();
    private TcpClient? _client;
    private NetworkStream? _stream;
    private string _host = string.Empty;
    private int _port;

    public bool IsOpen
    {
        get { lock (_sync) return IsOpenLocked(); }
    }

    public string DisplayName
    {
        get { lock (_sync) return IsOpenLocked() ? $"TCP {_host}:{_port}" : "TCP"; }
    }

    public void ConfigureBaudRate(int baudRate)
    {
        // TCP 无波特率概念。
    }

    public void Open(string target)
    {
        (string host, int port) = NetworkEndpoint.Parse(target);

        lock (_sync)
        {
            if (IsOpenLocked())
                throw new InvalidOperationException("TCP 连接已打开");

            var client = new TcpClient();
            try
            {
                using var cts = new CancellationTokenSource(ConnectTimeoutMs);
                client.ConnectAsync(host, port, cts.Token).GetAwaiter().GetResult();
                client.ReceiveTimeout = 200;
                client.SendTimeout = 300;

                NetworkStream stream = client.GetStream();
                stream.ReadTimeout = 200;
                stream.WriteTimeout = 300;

                _client = client;
                _stream = stream;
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
            _stream?.Dispose();
            _client?.Dispose();
            _stream = null;
            _client = null;
            _host = string.Empty;
            _port = 0;
        }
    }

    public string SendAndWait(string command, int timeoutMs, Func<string, bool>? accept = null)
    {
        lock (_sync)
        {
            NetworkStream stream = _stream ?? throw new InvalidOperationException("TCP 未连接");
            DrainLocked();

            byte[] payload = Encoding.ASCII.GetBytes(command + "\r\n");
            stream.Write(payload, 0, payload.Length);

            DateTime deadline = DateTime.UtcNow.AddMilliseconds(timeoutMs);
            while (DateTime.UtcNow < deadline)
            {
                string? line;
                try
                {
                    line = ReadLineLocked(stream, deadline);
                }
                catch (TimeoutException)
                {
                    continue;
                }

                if (string.IsNullOrWhiteSpace(line))
                    continue;

                line = line.Trim();
                if (accept is null || accept(line))
                    return line;
            }

            throw new TimeoutException($"等待 TCP 应答超时: {command}");
        }
    }

    private bool IsOpenLocked() => _client?.Connected == true && _stream is not null;

    private static string ReadLineLocked(NetworkStream stream, DateTime deadline)
    {
        var builder = new StringBuilder();
        while (DateTime.UtcNow < deadline)
        {
            int remaining = (int)Math.Max(1, (deadline - DateTime.UtcNow).TotalMilliseconds);
            stream.ReadTimeout = Math.Min(remaining, 200);

            int value;
            try
            {
                value = stream.ReadByte();
            }
            catch (IOException ex) when (IsTimeout(ex))
            {
                continue;
            }
            catch (SocketException ex) when (ex.SocketErrorCode == SocketError.TimedOut)
            {
                continue;
            }

            if (value < 0)
                throw new IOException("TCP 连接已关闭");
            if (value == '\n')
                return builder.ToString().TrimEnd('\r');

            builder.Append((char)value);
            if (builder.Length > MaxLineLength)
                throw new IOException("TCP 应答行过长");
        }

        throw new TimeoutException("读取 TCP 应答超时");
    }

    private void DrainLocked()
    {
        if (_stream is null)
            return;

        try
        {
            while (_stream.DataAvailable)
                _stream.ReadByte();
        }
        catch (IOException)
        {
            // 输入缓冲区 drained 失败不影响后续读取。
        }
    }

    private static bool IsTimeout(IOException ex)
    {
        return ex.InnerException is SocketException socket && socket.SocketErrorCode == SocketError.TimedOut
               || ex.Message.Contains("timeout", StringComparison.OrdinalIgnoreCase);
    }

    public void Dispose() => Close();
}
