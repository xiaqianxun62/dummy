using System.IO.Ports;
using System.Text;

namespace DummyWpfUpper.Services;

/// <summary>
/// 串口 ASCII 传输层。
/// </summary>
public sealed class SerialAsciiTransport : IAsciiTransport
{
    private readonly object _sync = new();
    private SerialPort? _port;

    public int BaudRate { get; private set; }

    public bool IsOpen
    {
        get { lock (_sync) return _port?.IsOpen == true; }
    }

    public string PortName
    {
        get { lock (_sync) return _port?.PortName ?? string.Empty; }
    }

    public string DisplayName => IsOpen ? $"串口 {PortName}" : "串口";

    public SerialAsciiTransport(int baudRate = 115200)
    {
        BaudRate = baudRate > 0 ? baudRate : 115200;
    }

    public static string[] GetAvailablePorts() => SerialPort.GetPortNames();

    public void ConfigureBaudRate(int baudRate)
    {
        if (baudRate > 0)
            BaudRate = baudRate;
    }

    public void Open(string portName)
    {
        lock (_sync)
        {
            if (_port?.IsOpen == true)
                throw new InvalidOperationException("串口已打开");

            _port = new SerialPort(portName, BaudRate, Parity.None, 8, StopBits.One)
            {
                Handshake = Handshake.None,
                NewLine = "\r\n",
                Encoding = Encoding.ASCII,
                ReadTimeout = 200,
                WriteTimeout = 300
            };
            _port.Open();
            DrainLocked();
        }
    }

    public void Close()
    {
        lock (_sync)
        {
            if (_port is null)
                return;

            if (_port.IsOpen)
                _port.Close();
            _port.Dispose();
            _port = null;
        }
    }

    public string SendAndWait(string command, int timeoutMs, Func<string, bool>? accept = null)
    {
        lock (_sync)
        {
            SerialPort port = _port ?? throw new InvalidOperationException("串口未打开");
            DrainLocked();
            port.WriteLine(command);

            DateTime deadline = DateTime.UtcNow.AddMilliseconds(timeoutMs);
            while (DateTime.UtcNow < deadline)
            {
                int remaining = (int)Math.Max(1, (deadline - DateTime.UtcNow).TotalMilliseconds);
                port.ReadTimeout = Math.Min(remaining, 200);

                string? line;
                try
                {
                    line = port.ReadLine();
                }
                catch (TimeoutException)
                {
                    continue;
                }
                catch (InvalidOperationException)
                {
                    throw new InvalidOperationException("串口在等待应答时被关闭");
                }

                if (string.IsNullOrWhiteSpace(line))
                    continue;

                line = line.Trim();
                if (accept is null || accept(line))
                    return line;
            }

            throw new TimeoutException($"等待串口应答超时: {command}");
        }
    }

    private void DrainLocked()
    {
        if (_port?.IsOpen == true)
            _port.DiscardInBuffer();
    }

    public void Dispose() => Close();
}
