using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;

namespace DummyWpfUpper.Services;

/// <summary>
/// TCP 服务端 ASCII 传输层：监听本地端口，等待下位机作为客户端接入。
/// </summary>
public sealed class TcpServerAsciiTransport : IAsciiTransport
{
    private const int MaxLineLength = 4096;

    private readonly object _sync = new();
    private TcpListener? _listener;
    private TcpClient? _client;
    private NetworkStream? _stream;
    private CancellationTokenSource? _cts;
    private Task? _acceptTask;
    private string _host = string.Empty;
    private int _port;

    public bool IsOpen
    {
        get { lock (_sync) return _listener is not null; }
    }

    public string DisplayName
    {
        get { lock (_sync) return _listener is not null ? $"TCP 服务端 {_host}:{_port}" : "TCP 服务端"; }
    }

    public void ConfigureBaudRate(int baudRate)
    {
        // TCP 无波特率概念。
    }

    public void Open(string target)
    {
        (string host, int port) = NetworkEndpoint.Parse(target);
        IPAddress address = NetworkEndpoint.ResolveBindAddress(host);

        lock (_sync)
        {
            if (_listener is not null)
                throw new InvalidOperationException("TCP 服务端已启动");

            var listener = new TcpListener(address, port);
            listener.Start();

            _listener = listener;
            _host = host;
            _port = port;
            _cts = new CancellationTokenSource();
            CancellationToken token = _cts.Token;
            _acceptTask = Task.Run(async () => await AcceptClientAsync(listener, token).ConfigureAwait(false), token);
        }
    }

    public void Close()
    {
        CancellationTokenSource? cts;
        TcpListener? listener;
        TcpClient? client;
        NetworkStream? stream;
        Task? acceptTask;

        lock (_sync)
        {
            cts = _cts;
            listener = _listener;
            client = _client;
            stream = _stream;
            acceptTask = _acceptTask;

            _cts = null;
            _listener = null;
            _client = null;
            _stream = null;
            _acceptTask = null;
            _host = string.Empty;
            _port = 0;
        }

        cts?.Cancel();
        listener?.Stop();
        stream?.Dispose();
        client?.Dispose();

        try
        {
            acceptTask?.Wait(TimeSpan.FromMilliseconds(200));
        }
        catch
        {
            // 接受任务已取消或异常退出，关闭时忽略。
        }

        cts?.Dispose();
    }

    public string SendAndWait(string command, int timeoutMs, Func<string, bool>? accept = null)
    {
        NetworkStream stream = WaitForClient(command, timeoutMs);
        DrainLocked(stream);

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

        throw new TimeoutException($"等待 TCP 客户端应答超时: {command}");
    }

    private async Task AcceptClientAsync(TcpListener listener, CancellationToken token)
    {
        try
        {
            TcpClient client = await listener.AcceptTcpClientAsync(token).ConfigureAwait(false);
            client.ReceiveTimeout = 200;
            client.SendTimeout = 300;
            NetworkStream stream = client.GetStream();
            stream.ReadTimeout = 200;
            stream.WriteTimeout = 300;

            lock (_sync)
            {
                if (_cts?.IsCancellationRequested == true)
                {
                    client.Dispose();
                    return;
                }

                _client = client;
                _stream = stream;
            }
        }
        catch (OperationCanceledException)
        {
            // 正常关闭。
        }
        catch (ObjectDisposedException)
        {
            // 正常关闭。
        }
        catch (IOException)
        {
            // 客户端提前断开，下次连接可再次接入。
        }
        catch (SocketException)
        {
            // 客户端提前断开，下次连接可再次接入。
        }
    }

    private NetworkStream WaitForClient(string command, int timeoutMs)
    {
        DateTime deadline = DateTime.UtcNow.AddMilliseconds(timeoutMs);
        while (true)
        {
            lock (_sync)
            {
                if (_listener is null)
                    throw new InvalidOperationException("TCP 服务端未启动");
                if (_stream is not null)
                    return _stream;
            }

            if (DateTime.UtcNow >= deadline)
                throw new TimeoutException($"等待 TCP 客户端接入超时: {command}");

            Thread.Sleep(20);
        }
    }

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
                throw new IOException("TCP 客户端已断开");
            if (value == '\n')
                return builder.ToString().TrimEnd('\r');

            builder.Append((char)value);
            if (builder.Length > MaxLineLength)
                throw new IOException("TCP 应答行过长");
        }

        throw new TimeoutException("读取 TCP 应答超时");
    }

    private static void DrainLocked(NetworkStream stream)
    {
        try
        {
            while (stream.DataAvailable)
                stream.ReadByte();
        }
        catch (IOException)
        {
            // 清空输入缓冲区失败不影响后续读取。
        }
    }

    private static bool IsTimeout(IOException ex)
    {
        return ex.InnerException is SocketException socket && socket.SocketErrorCode == SocketError.TimedOut
               || ex.Message.Contains("timeout", StringComparison.OrdinalIgnoreCase);
    }

    public void Dispose() => Close();
}
