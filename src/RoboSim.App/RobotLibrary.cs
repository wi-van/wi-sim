using System.IO;
using System.IO.Compression;

namespace RoboSim.App;

internal sealed record LibraryRobot(string Name, string Path)
{
    public static IReadOnlyList<LibraryRobot> Discover()
    {
        string folder = System.IO.Path.Combine(AppContext.BaseDirectory, "data", "robot");
        if (!Directory.Exists(folder)) return Array.Empty<LibraryRobot>();
        return Directory.EnumerateFiles(folder, "*.robot")
            .OrderBy(System.IO.Path.GetFileName, StringComparer.OrdinalIgnoreCase)
            .Select(path => new LibraryRobot(System.IO.Path.GetFileNameWithoutExtension(path).Replace('-', ' '), path))
            .ToArray();
    }

    public void Validate()
    {
        using var file = File.OpenRead(Path);
        Span<byte> header = stackalloc byte[4];
        file.ReadExactly(header);
        long expected = ((long)header[0] << 24) | ((long)header[1] << 16) | ((long)header[2] << 8) | header[3];
        if (expected <= 0 || expected > 100_000_000)
            throw new InvalidDataException("机器人文件长度无效");
        using var zlib = new ZLibStream(file, CompressionMode.Decompress);
        using var output = new MemoryStream();
        zlib.CopyTo(output);
        if (output.Length != expected)
            throw new InvalidDataException("机器人文件内容不完整");
    }
}
