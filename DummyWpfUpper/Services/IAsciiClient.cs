namespace DummyWpfUpper.Services;

/// <summary>
/// 机器人 ASCII 协议客户端抽象。
/// </summary>
public interface IAsciiClient : IDisposable
{
    bool IsOpen { get; }

    string DisplayName { get; }

    void Open(string target);

    void Close();

    void Configure(int baudRate, char jointPrefix, int queryTimeoutMs, int motionAckTimeoutMs, int systemTimeoutMs);

    string SendAndWait(string command, int timeoutMs, Func<string, bool>? accept = null);

    double[] GetJointPositions(int? timeoutMs = null);

    double[] GetLinearPose(int? timeoutMs = null);

    double[] GetHomeOffset(int? timeoutMs = null);

    double[] GetBasePosition(int? timeoutMs = null);

    string SetCommandMode(int mode, int? timeoutMs = null);

    string SystemCommand(string command, string expected, int? timeoutMs = null);

    string SetMotorDce(int node, string parameter, int value, int? timeoutMs = null);

    string RebootMotor(int node, int? timeoutMs = null);

    int MoveJoint(double[] jointsDeg, double? speedDeg = null, int? timeoutMs = null);

    int MovePose(double[] poseMmDeg, double? speed = null, int? timeoutMs = null);
}
