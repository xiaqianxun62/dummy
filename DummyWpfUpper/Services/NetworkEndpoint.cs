using System.Globalization;
using System.Net;
using System.Net.Sockets;

namespace DummyWpfUpper.Services;

/// <summary>
/// 网络目标地址解析工具。
/// </summary>
public static class NetworkEndpoint
{
    public const int DefaultPort = 9000;

    public static (string Host, int Port) Parse(string target, int defaultPort = DefaultPort)
    {
        if (string.IsNullOrWhiteSpace(target))
            throw new ArgumentException("目标地址不能为空", nameof(target));

        string value = target.Trim();

        if (value.StartsWith('['))
        {
            int close = value.IndexOf(']');
            if (close < 0)
                throw new FormatException($"目标地址格式错误: {target}");

            string host = value[1..close];
            string rest = value[(close + 1)..];
            if (rest.Length == 0)
                return (host, defaultPort);
            if (!rest.StartsWith(':'))
                throw new FormatException($"目标地址格式错误: {target}");

            return (host, ParsePort(rest[1..], defaultPort));
        }

        int colon = value.LastIndexOf(':');
        if (colon >= 0 && int.TryParse(value[(colon + 1)..], NumberStyles.Integer, CultureInfo.InvariantCulture, out int port))
            return (value[..colon], ParsePort(port.ToString(CultureInfo.InvariantCulture), defaultPort));

        return (value, defaultPort);
    }

    public static string Build(string host, int port)
    {
        if (string.IsNullOrWhiteSpace(host))
            throw new ArgumentException("主机地址不能为空", nameof(host));
        if (port <= 0 || port > 65535)
            throw new ArgumentOutOfRangeException(nameof(port), "端口必须在 1~65535 范围内");

        string value = host.Trim();
        return value.Contains(':') ? $"[{value}]:{port}" : $"{value}:{port}";
    }

    public static IPAddress ResolveBindAddress(string host)
    {
        string value = host?.Trim() ?? string.Empty;
        if (value.Length == 0 || value == "*" || value == "0.0.0.0")
            return IPAddress.Any;
        if (value.Equals("localhost", StringComparison.OrdinalIgnoreCase))
            return IPAddress.Loopback;
        if (IPAddress.TryParse(value, out IPAddress? address))
            return address;

        IPAddress[] addresses = Dns.GetHostAddresses(value);
        IPAddress? ipv4 = addresses.FirstOrDefault(a => a.AddressFamily == AddressFamily.InterNetwork);
        return ipv4 ?? throw new FormatException($"无法解析监听地址: {host}");
    }

    private static int ParsePort(string value, int defaultPort)
    {
        if (string.IsNullOrWhiteSpace(value))
            return defaultPort;

        if (!int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int port) || port <= 0 || port > 65535)
            throw new FormatException($"端口格式错误: {value}");

        return port;
    }
}
