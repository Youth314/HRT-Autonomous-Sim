import json
import matplotlib.pyplot as plt

class TrackJsonViewer:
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

# 命令行用法
def main():
    import argparse
    parser = argparse.ArgumentParser(description="可视化赛道json文件")
    parser.add_argument('json_file', help='json文件路径')
    args = parser.parse_args()
    viewer = TrackJsonViewer()
    viewer.load_json(args.json_file)
    viewer.display()

if __name__ == "__main__":
    main()
