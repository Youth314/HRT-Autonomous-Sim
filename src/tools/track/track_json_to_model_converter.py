import os
import json

# 使用方法：在工作空间根目录下：
# source scripts/setup_envs.sh
# python3 src/tools/track/track_json_to_model_converter.py
# 要转换其他赛道，只需要修改 main() 函数中的 track_name 变量即可

class TrackJsonToModelConverter:
    """
    将赛道的json文件转换为模型文件
    模型文件指以赛道名命名的文件夹，里面包含一个 model.sdf 文件和一个 model.config 文件
    """
    def __init__(self, json_file_path, model_file_path):
        # json_file_path: 赛道的json文件路径
        self.json_file_path = json_file_path
        # model_file_path: 模型文件的保存根目录
        self.model_file_dir = model_file_path

    def get_model_folder_path(self, track_name):
        return os.path.join(self.model_file_dir, track_name)

    def convert(self, overwrite=False):
        # 读取 json 文件
        track_data = self.read_json_file()

        # 检查模型文件夹是否存在
        track_name = track_data['track_name']
        if self.check_model_folder_exists(track_name):
            if overwrite:
                print(f"模型文件夹已存在，将覆盖: {track_name}")
            else:
                print(f"模型文件夹已存在，跳过转换: {track_name}")
                return

        # 创建模型文件夹
        self.create_model_folder(track_data)
        # 生成 model.sdf 文件内容
        sdf_content = self.generate_sdf_content(track_data)
        # 生成 model.config 文件内容
        config_content = self.generate_config_content(track_data)

        # 将 sdf 内容写入文件
        self.write_sdf_file(sdf_content, track_data['track_name'])
        # 将 config 内容写入文件
        self.write_config_file(config_content, track_data['track_name'])
        
    def read_json_file(self):
        print(f"正在读取赛道json文件: {self.json_file_path}")
        with open(self.json_file_path, 'r') as f:
            track_data = json.load(f)
        return track_data
    
    def check_model_folder_exists(self, track_name):
        model_folder_path = self.get_model_folder_path(track_name)
        return os.path.exists(model_folder_path)

    def create_model_folder(self, track_data):
        # 文件夹名以json文件名命名
        model_folder_path = self.get_model_folder_path(track_data['track_name'])
        if not os.path.exists(model_folder_path): # 如果模型文件夹不存在，则创建
            os.makedirs(model_folder_path)

    def generate_sdf_content(self, track_data):
        print(f"正在生成SDF内容 for track: {track_data['track_name']}")
        lines = [
            '<?xml version="1.0" encoding="UTF-8"?>',
            '<sdf version="1.8">',
            f'    <model name="{track_data["track_name"]}">',
            '        <static>true</static>',
            '        <type>track</type>',
        ]

        for cone in track_data.get('cones', []):
            cone_uri = f'model://cones/{cone["size"]}_{cone["color"]}_cone'
            cone_pose = (
                f'{cone["x"]:.3f} {cone["y"]:.3f} {cone["z"]:.3f} '
                f'{cone["roll"]:.3f} {cone["pitch"]:.3f} {cone["yaw"]:.3f}'
            )

            lines.extend([
                f'        <!--{cone["name"]}-->',
                '        <include>',
                f'            <name>{cone["name"]}</name>',
                f'            <uri>{cone_uri}</uri>',
                f'            <pose>{cone_pose}</pose>',
                '        </include>',
            ])

        lines.extend([
            '    </model>',
            '</sdf>',
        ])
        return '\n'.join(lines)

    def generate_config_content(self, track_data):
        print(f"正在生成Config内容 for track: {track_data['track_name']}")

        lines = [
            '<?xml version="1.0"?>',
            '<model>',
            f'  <name>{track_data["track_name"]}</name>',
            '  <version>1.0</version>',
            '  <sdf version="1.8">model.sdf</sdf>',
            '  <description>',
            f'    {track_data["track_name"]}',
            '  </description>',
            '</model>',
        ]
        return '\n'.join(lines)

    def write_sdf_file(self, sdf_content, track_name):
        sdf_file_path = os.path.join(self.get_model_folder_path(track_name), 'model.sdf')
        with open(sdf_file_path, 'w') as f:
            f.write(sdf_content)
        print(f"SDF文件已写入: {sdf_file_path}")

    def write_config_file(self, config_content, track_name):
        config_file_path = os.path.join(self.get_model_folder_path(track_name), 'model.config')
        with open(config_file_path, 'w') as f:
            f.write(config_content)
        print(f"Config文件已写入: {config_file_path}")

def main():
    # 从环境变量获取赛道的json文件目录
    json_file_dir = os.path.join(os.getenv('HPS_WS_PATH'), 'src', 'hps_core', 'tracks')
    # 从环境变量获取模型文件的保存根目录
    model_file_dir = os.path.join(os.getenv('HPS_WS_PATH'), 'src', 'hps_description', 'models', 'tracks')
    
    track_name = 'FSD_racetrack/fsd_racetrack_10' # 赛道名称
    json_file_path = os.path.join(json_file_dir, f'{track_name}.json')

    converter = TrackJsonToModelConverter(json_file_path, model_file_dir)
    converter.convert(overwrite=True)

if __name__ == "__main__":
    main()
