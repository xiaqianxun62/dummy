namespace DummyWpfUpper.Services;

/// <summary>
/// 上位机支持的 ASCII 通讯链路类型。
/// </summary>
public enum AsciiConnectionType
{
    Serial,
    Tcp,
    Udp,
    TcpServer,
    UdpServer
}
