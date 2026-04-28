import os
import json
import matplotlib.pyplot as plt

# 使用方法：在工作空间根目录下：
# source scripts/setup.sh
# python3 src/tools/track/track_json_viewer.py
# 要查看其他赛道，只需要修改 main() 函数中的 track_name 变量即可

class TrackJsonViewer:
    """
    可视化赛道的json文件
    """

    def __init__(self):
        self.data = None  # json 文件内容

    def load_json(self, json_file):
        with open(json_file, 'r') as f:
            self.data = json.load(f)

    def load_dict(self, data_dict):
        self.data = data_dict

    def display(self):
        if self.data is None:
            print("No data loaded.")
            return

        cones = self.data.get("cones", [])
        mid_points = self.data.get("mid_points", [])

        # 绘制锥桶（无文字说明）
        color_map = {"red": "r", "blue": "b", "yellow": "y", "orange": "orange"}
        for cone in cones:
            x, y = cone["x"], cone["y"]
            color = color_map.get(cone.get("color", "yellow"), "k")
            size = 60 if cone.get("size", "small") == "big" else 30
            plt.scatter(x, y, c=color, s=size, label=cone["color"] if size==60 else None, edgecolors='k', alpha=0.8)

        # 绘制中点为绿色点，但不连接
        if mid_points:
            mx = [p["x"] for p in mid_points]
            my = [p["y"] for p in mid_points]
            plt.scatter(mx, my, c='g', s=20, label='mid_points', alpha=0.7)

        # 绘制起点
        start = self.data.get("start_pose", None)
        if start:
            plt.scatter([start["x"]], [start["y"]], c='m', s=80, marker='*', label='start')

        plt.axis('equal')
        plt.xlabel('X')
        plt.ylabel('Y')
        plt.title(self.data.get("track_name", "Track Viewer"))
        handles, labels = plt.gca().get_legend_handles_labels()
        by_label = dict(zip(labels, handles))
        plt.legend(by_label.values(), by_label.keys())
        plt.grid(True)
        plt.show()

def main():
    workspace_root = os.getenv('HPS_WS_PATH') or os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
    # 从环境变量获取赛道的 json 文件目录
    json_file_dir = os.path.join(workspace_root, 'src', 'hps', 'hps_description', 'tracks', 'default')

    track_name = 'fsd_racetrack_6' # 赛道名称
    json_file_path = os.path.join(json_file_dir, f'{track_name}.track.json')

    viewer = TrackJsonViewer()
    viewer.load_json(json_file_path)
    viewer.display()

if __name__ == "__main__":
    main()
