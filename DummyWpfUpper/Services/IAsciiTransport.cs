namespace DummyWpfUpper.Services;

/// <summary>
/// ASCII 指令协议的底层通讯链路抽象。
/// </summary>
public interface IAsciiTransport : IDisposable
{
    bool IsOpen { get; }

    string DisplayName { get; }

    void Open(string target);

    void Close();

    void ConfigureBaudRate(int baudRate);

    string SendAndWait(string command, int timeoutMs, Func<string, bool>? accept = null);
}
