
import os
import sys
sys.path.append(os.path.join(os.environ.get('HPS_WS_PATH', '.'), 'src', 'tools', 'track'))
from track_json_viewer import TrackJsonViewer

def main():
	# 获取工作空间路径
	ws_path = os.environ.get('HPS_WS_PATH')
	if not ws_path:
		print('请先设置环境变量 HPS_WS_PATH')
		return
	# 构造json文件路径
	json_path = os.path.join(ws_path, 'src', 'hps_core', 'tracks', 'figure8.json')
	if not os.path.exists(json_path):
		print(f'找不到json文件: {json_path}')
		return
	viewer = TrackJsonViewer()
	viewer.load_json(json_path)
	viewer.display()

if __name__ == "__main__":
	main()
