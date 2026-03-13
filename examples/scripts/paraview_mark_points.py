import csv
import importlib
import os

try:
    vtk = importlib.import_module("vtk")
except ImportError:
    vtk = None


# 直接修改这里即可替换成别的点。
# 格式: (规范点ID, x, y, z)
POINTS = [
    (0, 32.2375, -21.6837, 109.2280),
    (1, 32.1864, -20.2222, 107.6910),
    (2, 32.1344, -18.6864, 109.1540),
    (3, 32.1855, -20.1479, 110.6910),
    (4, 32.2289, -21.4340, 109.2220),
    (5, 32.1430, -18.9362, 109.1600),
]

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUTPUT_DIR = os.path.abspath(
    os.path.join(SCRIPT_DIR, "..", "output", "f16-retate_add_cf_only")
)
BASE_NAME = "face_13_attempt_1_mark_points"


def ensure_output_dir(path):
    os.makedirs(path, exist_ok=True)


def build_polydata(points_with_ids):
    if vtk is None:
        raise RuntimeError("vtk 不可用，无法生成 VTP。")

    polydata = vtk.vtkPolyData()
    vtk_points = vtk.vtkPoints()
    verts = vtk.vtkCellArray()

    ids = vtk.vtkIntArray()
    ids.SetName("ID")

    labels = vtk.vtkStringArray()
    labels.SetName("Label")

    for point_id, x, y, z in points_with_ids:
        vtk_index = vtk_points.InsertNextPoint(x, y, z)

        verts.InsertNextCell(1)
        verts.InsertCellPoint(vtk_index)

        ids.InsertNextValue(point_id)
        labels.InsertNextValue(f"ID={point_id}")

    polydata.SetPoints(vtk_points)
    polydata.SetVerts(verts)
    polydata.GetPointData().AddArray(ids)
    polydata.GetPointData().AddArray(labels)
    polydata.GetPointData().SetActiveScalars("ID")
    return polydata


def write_vtp(polydata, output_path):
    if vtk is None:
        raise RuntimeError("vtk 不可用，无法写出 VTP。")

    writer = vtk.vtkXMLPolyDataWriter()
    writer.SetFileName(output_path)
    writer.SetInputData(polydata)
    writer.Write()


def write_csv(points_with_ids, output_path):
    with open(output_path, "w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(["ID", "X", "Y", "Z", "Label"])
        for point_id, x, y, z in points_with_ids:
            writer.writerow([point_id, x, y, z, f"ID={point_id}"])


def try_show_in_paraview(vtp_path):
    try:
        paraview_simple = importlib.import_module("paraview.simple")
    except ImportError:
        print("paraview.simple 不可用，只生成文件，不自动显示。")
        return

    reader = paraview_simple.XMLPolyDataReader(
        registrationName=BASE_NAME,
        FileName=[vtp_path],
    )
    view = paraview_simple.GetActiveViewOrCreate("RenderView")
    display = paraview_simple.Show(reader, view)

    if hasattr(display, "Representation"):
        display.Representation = "Points"
    if hasattr(display, "PointSize"):
        display.PointSize = 12
    if hasattr(display, "RenderPointsAsSpheres"):
        display.RenderPointsAsSpheres = 1

    if hasattr(display, "PointLabelVisibility"):
        display.PointLabelVisibility = 1
    if hasattr(display, "PointLabelArrayName"):
        display.PointLabelArrayName = "Label"
    if hasattr(display, "LabelVisibility"):
        display.LabelVisibility = 1
    if hasattr(display, "LabelArrayName"):
        display.LabelArrayName = "Label"

    paraview_simple.ResetCamera(view)
    paraview_simple.Render(view)
    print("已尝试在 ParaView 中加载并显示点标签。")


def main():
    ensure_output_dir(OUTPUT_DIR)

    vtp_path = os.path.abspath(os.path.join(OUTPUT_DIR, BASE_NAME + ".vtp"))
    csv_path = os.path.abspath(os.path.join(OUTPUT_DIR, BASE_NAME + ".csv"))

    write_csv(POINTS, csv_path)
    print(f"已写出 CSV: {csv_path}")
    print("在 ParaView 中可直接打开 CSV，然后使用 Table To Points。")
    print("X 列选 X，Y 列选 Y，Z 列选 Z，再把标签数组设为 Label 或 ID。")

    if vtk is None:
        print("当前 Python 环境没有 vtk，已跳过 VTP 生成。")
        print("如果你想直接生成 VTP，请改用 ParaView 自带的 pvpython 运行，或安装带 vtk 的 Python 环境。")
        return

    polydata = build_polydata(POINTS)
    write_vtp(polydata, vtp_path)

    print(f"已写出 VTP: {vtp_path}")
    print("在 ParaView 中可直接打开 VTP；若未自动显示标签，可在 Display 中把标签数组设为 Label。")

    try_show_in_paraview(vtp_path)


if __name__ == "__main__":
    main()