using System.Globalization;

namespace DummyWpfUpper.Services;

/// <summary>
/// 与底层链路无关的 ASCII 协议客户端。
/// 串口、TCP、UDP 共用同一套指令与应答解析。
/// </summary>
public class AsciiProtocolClient : IAsciiClient
{
    private char _jointPrefix = '>';
    private int _defaultQueryTimeoutMs = 300;
    private int _defaultMotionAckTimeoutMs = 300;
    private int _defaultSystemTimeoutMs = 500;

    public AsciiProtocolClient(IAsciiTransport transport)
    {
        Transport = transport ?? throw new ArgumentNullException(nameof(transport));
    }

    public IAsciiTransport Transport { get; private set; }

    public char JointPrefix => _jointPrefix;

    public bool IsOpen => Transport.IsOpen;

    public string DisplayName => Transport.DisplayName;

    public void SetTransport(IAsciiTransport transport)
    {
        if (transport is null)
            throw new ArgumentNullException(nameof(transport));
        if (ReferenceEquals(Transport, transport))
            return;

        Close();
        Transport = transport;
    }

    public void Configure(int baudRate, char jointPrefix, int queryTimeoutMs, int motionAckTimeoutMs, int systemTimeoutMs)
    {
        Transport.ConfigureBaudRate(baudRate);
        _jointPrefix = jointPrefix;
        _defaultQueryTimeoutMs = queryTimeoutMs > 0 ? queryTimeoutMs : 300;
        _defaultMotionAckTimeoutMs = motionAckTimeoutMs > 0 ? motionAckTimeoutMs : 300;
        _defaultSystemTimeoutMs = systemTimeoutMs > 0 ? systemTimeoutMs : 500;
    }

    public void Open(string target) => Transport.Open(target);

    public void Close() => Transport.Close();

    public string SendAndWait(string command, int timeoutMs, Func<string, bool>? accept = null)
        => Transport.SendAndWait(command, timeoutMs, accept);

    private string SendQuery(string command, int expectedValueCount, int? timeoutMs)
    {
        int timeout = timeoutMs ?? _defaultQueryTimeoutMs;
        bool IsValid(string line) => line.StartsWith("ok ", StringComparison.Ordinal)
                                     && ParseValues(line).Count == expectedValueCount;

        try
        {
            return SendAndWait(command, timeout, IsValid);
        }
        catch (TimeoutException)
        {
            return SendAndWait(command, timeout, IsValid);
        }
    }

    public double[] GetJointPositions(int? timeoutMs = null)
    {
        string line = SendQuery("#GETJPOS", 6, timeoutMs);
        return ParseValues(line).ToArray();
    }

    public double[] GetLinearPose(int? timeoutMs = null)
    {
        string line = SendQuery("#GETLPOS", 6, timeoutMs);
        return ParseValues(line).ToArray();
    }

    public double[] GetHomeOffset(int? timeoutMs = null)
    {
        string line = SendQuery("#GET_HOME_OFFSET", 6, timeoutMs);
        return ParseValues(line).ToArray();
    }

    public double[] GetBasePosition(int? timeoutMs = null)
    {
        string line = SendQuery("#GET_BASE_POS", 3, timeoutMs);
        return ParseValues(line).ToArray();
    }

    public string SetCommandMode(int mode, int? timeoutMs = null)
        => SystemCommand($"#CMDMODE {mode}", "command mode", timeoutMs);

    public string SystemCommand(string command, string expected, int? timeoutMs = null)
    {
        return SendAndWait(
            command,
            timeoutMs ?? _defaultSystemTimeoutMs,
            l => l.Contains(expected, StringComparison.OrdinalIgnoreCase));
    }

    public string SetMotorDce(int node, string parameter, int value, int? timeoutMs = null)
    {
        if (node < 1 || node > 6)
            throw new ArgumentException("电机节点必须是 1~6", nameof(node));
        return SystemCommand($"#SET_DCE_{parameter} {node} {value}", "DCE_" + parameter, timeoutMs);
    }

    public string RebootMotor(int node, int? timeoutMs = null)
    {
        if (node < 1 || node > 6)
            throw new ArgumentException("电机节点必须是 1~6", nameof(node));
        return SystemCommand($"#REBOOT {node}", "REBOOT MOTOR", timeoutMs);
    }

    public int MoveJoint(double[] jointsDeg, double? speedDeg = null, int? timeoutMs = null)
    {
        if (jointsDeg.Length != 6)
            throw new ArgumentException("关节目标必须是 6 个角度", nameof(jointsDeg));

        string body = string.Join(",", jointsDeg.Select(Fmt));
        if (speedDeg.HasValue)
            body += "," + Fmt(speedDeg.Value);

        string line = SendAndWait(
            _jointPrefix + body,
            timeoutMs ?? _defaultMotionAckTimeoutMs,
            l => int.TryParse(l, NumberStyles.Integer, CultureInfo.InvariantCulture, out _));

        return int.Parse(line, CultureInfo.InvariantCulture);
    }

    public int MovePose(double[] poseMmDeg, double? speed = null, int? timeoutMs = null)
    {
        if (poseMmDeg.Length != 6)
            throw new ArgumentException("笛卡尔目标必须是 6 个值", nameof(poseMmDeg));

        string body = string.Join(",", poseMmDeg.Select(Fmt));
        if (speed.HasValue)
            body += "," + Fmt(speed.Value);

        string line = SendAndWait(
            "@" + body,
            timeoutMs ?? _defaultMotionAckTimeoutMs,
            l => int.TryParse(l, NumberStyles.Integer, CultureInfo.InvariantCulture, out _));

        return int.Parse(line, CultureInfo.InvariantCulture);
    }

    private static string Fmt(double value) => value.ToString("F2", CultureInfo.InvariantCulture);

    private static List<double> ParseValues(string line)
    {
        var values = new List<double>();
        string[] parts = line.Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
        foreach (string part in parts)
        {
            if (double.TryParse(part, NumberStyles.Float, CultureInfo.InvariantCulture, out double value))
                values.Add(value);
        }
        return values;
    }

    public void Dispose() => Close();
}
