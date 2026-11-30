namespace DummyWpfUpper.Services;

/// <summary>
/// 串口 ASCII 客户端。
/// 保留原有 API，内部改为复用通用协议客户端与串口传输层。
/// </summary>
public sealed class SerialAsciiClient : AsciiProtocolClient
{
    public SerialAsciiClient(int baudRate = 115200)
        : base(new SerialAsciiTransport(baudRate))
    {
    }

    public static string[] GetAvailablePorts() => SerialAsciiTransport.GetAvailablePorts();

    public int BaudRate => ((SerialAsciiTransport)Transport).BaudRate;

    public string PortName => ((SerialAsciiTransport)Transport).PortName;
}
