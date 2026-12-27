// Compiled against the local SOLIDWORKS interop assembly. No path supplied by
// the web client is ever used by this program.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using System.Windows.Forms;
using SolidWorks.Interop.sldworks;

static class SolidWorksImporter
{
    [STAThread]
    static int Main()
    {
        Console.OutputEncoding = new UTF8Encoding(false);
        try
        {
            string path;
            using (var picker = new OpenFileDialog {
                Title = "导入已保存的 SOLIDWORKS 模型 · 只读",
                Filter = "SOLIDWORKS 零件与装配体|*.sldprt;*.sldasm",
                CheckFileExists = true, Multiselect = false, RestoreDirectory = true
            })
            using (var owner = new Form {
                ShowInTaskbar = false, Opacity = 0, TopMost = true,
                StartPosition = FormStartPosition.CenterScreen
            })
            {
                owner.Show();
                if (picker.ShowDialog(owner) != DialogResult.OK) return 2;
                path = Path.GetFullPath(picker.FileName);
            }
            if (path.StartsWith(@"\\") || new DriveInfo(Path.GetPathRoot(path)).DriveType == DriveType.Network)
                throw new InvalidDataException("请将可信的模型及引用复制到本机磁盘后再导入。");
            ReadSelectedModel(path, Path.Combine(System.Environment.CurrentDirectory, "mesh.stl"));
            Console.Write(Path.GetFileName(path));
            return 0;
        }
        catch (InvalidDataException ex) { Console.Write(ex.Message); }
        catch (COMException ex) { Console.Write("SOLIDWORKS 无法完成导入（0x{0:X8}），请检查许可、模型和引用文件。", ex.ErrorCode); }
        catch (Exception ex) { Console.Write("无法读取模型（{0}），请检查本机安装和文件格式。", ex.GetType().Name); }
        return 1;
    }

    // COM may return the background application left running by SOLIDWORKS.
    // Only release the document we opened. Never close a pre-existing document
    // or session, write to the source, or change export/configuration settings.
    internal static void ReadSelectedModel(string path, string output)
    {
        var oldPids = Process.GetProcessesByName("SLDWORKS").Select(p => p.Id).ToArray();
        var app = (ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application", true));
        bool owns = false;
        try
        {
            owns = !oldPids.Contains(app.GetProcessID()) && !app.Visible && !app.UserControl && app.GetDocumentCount()==0;
            var existing = app.GetOpenDocumentByName(path) as IModelDoc2;
            if (existing != null && !String.Equals(existing.GetPathName(),path,StringComparison.OrdinalIgnoreCase))
                throw new InvalidDataException("已打开同名文件，请检查来源路径。");
            if (existing == null && app.GetDocumentCount() != 0)
                throw new InvalidDataException("本机会话有其他文档，请先在 SOLIDWORKS 中打开目标模型，再回来选择该文件。");
            var previousDir = app.GetCurrentWorkingDirectory();
            try
            {
                if (existing == null) app.SetCurrentWorkingDirectory(Path.GetDirectoryName(path));
                Export(app, path, output, existing);
            }
            finally
            {
                if (existing == null)
                {
                    var doc = app.GetOpenDocumentByName(path) as IModelDoc2;
                    if (doc != null && String.Equals(doc.GetPathName(),path,StringComparison.OrdinalIgnoreCase)
                        && doc.IsOpenedReadOnly() && !doc.GetSaveFlag())
                        app.CloseDoc(doc.GetTitle());
                    if (!String.IsNullOrEmpty(previousDir)) app.SetCurrentWorkingDirectory(previousDir);
                }
            }
        }
        finally
        {
            try { if (owns && !app.Visible && !app.UserControl && app.GetDocumentCount()==0) app.ExitApp(); }
            finally { Marshal.FinalReleaseComObject(app); }
        }
    }

    static void Export(ISldWorks app, string source, string output, IModelDoc2 existing)
    {
        string ext = Path.GetExtension(source).ToLowerInvariant();
        if (ext != ".sldprt" && ext != ".sldasm") throw new InvalidDataException("请选择 SLDPRT 或 SLDASM。");
        int errors = 0, warnings = 0, kind = ext == ".sldprt" ? 1 : 2;
        // Silent, read-only, force fully resolved, external references in memory.
        const int options = 1 | 2 | 64 | 512;
        IModelDoc2 model = existing ?? app.OpenDoc6(source, kind, options, "", ref errors, ref warnings);
        if (model == null)
            throw new InvalidDataException(String.Format("SOLIDWORKS 打开失败（{0}），请检查文件版本和完整性。", errors));
        if (!String.Equals(model.GetPathName(),source,StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException("SOLIDWORKS 返回的文档路径不一致，请检查同名文件。");
        if ((errors & 2) != 0)
            throw new InvalidDataException("无法定位装配体的引用文件。请先在 SOLIDWORKS 中修复引用并保存。");
        using (var stream = new FileStream(output, FileMode.CreateNew, FileAccess.Write, FileShare.None))
        using (var writer = new BinaryWriter(stream))
        {
            writer.Write(new byte[84]);
            if (kind == 1)
            {
                WriteMesh(writer, ((IPartDoc)model).GetTessTriangles(true) as float[], null);
            }
            else
            {
                var root = model.ConfigurationManager.ActiveConfiguration.GetRootComponent3(true);
                WriteChildren(writer, root, new Dictionary<string, float[]>(StringComparer.OrdinalIgnoreCase));
            }
            int count = (int)((stream.Length - 84) / 50);
            if (count == 0)
                throw new InvalidDataException("没有可见三角面。请解析轻化零件、显示实体后保存模型，或导入 STEP。");
            stream.Position = 80;
            writer.Write(count);
        }
    }

    // Transform2 already maps a component to the root assembly, including
    // nested subassemblies. Re-using shared part meshes saves many COM calls.
    static void WriteChildren(BinaryWriter writer, IComponent2 parent, Dictionary<string, float[]> cache)
    {
        var children = parent.GetChildren() as object[];
        if (children == null) return;
        foreach (IComponent2 component in children)
        {
            if (component.IsSuppressed() || component.IsHidden(false)) continue;
            var model = component.GetModelDoc2() as IModelDoc2;
            if (model == null)
                throw new InvalidDataException("装配体包含未解析的零件。请解除轻化并保存后重试。");
            if (model.GetType() == 2)
            {
                WriteChildren(writer, component, cache);
                continue;
            }
            var transform = (double[])component.Transform2.ArrayData;
            string config = component.ReferencedConfiguration;
            if (model.ConfigurationManager.ActiveConfiguration.Name == config)
            {
                string key = component.GetPathName() + "|" + config;
                float[] mesh;
                if (!cache.TryGetValue(key, out mesh))
                {
                    mesh = ((IPartDoc)model).GetTessTriangles(true) as float[];
                    cache[key] = mesh;
                }
                WriteMesh(writer, mesh, transform);
            }
            else
            {
                // A part's active configuration can differ between instances.
                // Read that occurrence's faces without switching configurations.
                object info;
                var bodies = component.GetBodies3(-1, out info) as object[];
                if (bodies == null) continue;
                foreach (IBody2 body in bodies)
                {
                    if (!body.Visible) continue;
                    var faces = body.GetFaces() as object[];
                    if (faces == null) continue;
                    foreach (IFace2 face in faces)
                        WriteMesh(writer, face.GetTessTriangles(true) as float[], transform);
                }
            }
        }
    }

    static void WriteMesh(BinaryWriter writer, float[] mesh, double[] m)
    {
        if (mesh == null) return;
        const int maxTriangles = 2000000;
        if (writer.BaseStream.Position - 84 + (mesh.Length / 9L) * 50 > maxTriangles * 50L)
            throw new InvalidDataException("模型超过 200 万个三角面。请先简化配置、隐藏紧固件或降低图像品质。");
        var tri = new float[9];
        for (int i = 0; i + 8 < mesh.Length; i += 9)
        {
            if (m == null) Array.Copy(mesh, i, tri, 0, 9);
            else for (int j = 0; j < 9; j += 3)
            {
                double x = mesh[i+j], y = mesh[i+j+1], z = mesh[i+j+2];
                for (int k = 0; k < 3; k++)
                    tri[j+k] = (float)((x*m[k] + y*m[k+3] + z*m[k+6])*m[12] + m[k+9]);
            }
            double ux = tri[3]-tri[0], uy = tri[4]-tri[1], uz = tri[5]-tri[2];
            double vx = tri[6]-tri[0], vy = tri[7]-tri[1], vz = tri[8]-tri[2];
            double nx = uy*vz-uz*vy, ny = uz*vx-ux*vz, nz = ux*vy-uy*vx;
            double norm = Math.Sqrt(nx*nx + ny*ny + nz*nz);
            if (!(norm > 0) || Double.IsInfinity(norm)) continue;
            writer.Write((float)(nx/norm));
            writer.Write((float)(ny/norm));
            writer.Write((float)(nz/norm));
            foreach (float v in tri) writer.Write(v);
            writer.Write((ushort)0);
        }
    }
}
