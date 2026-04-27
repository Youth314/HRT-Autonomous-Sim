import type { TrackOption } from '../config/types';

interface TrackSelectorProps {
  inputValue: string;
  options: TrackOption[];
  inputDir: string;
  outputDir: string;
  onInputChange: (value: string) => void;
  onLoadSelected: () => void;
  onOpenFile: () => void;
}

export function TrackSelector(props: TrackSelectorProps) {
  const { inputValue, inputDir, onInputChange, onLoadSelected, onOpenFile, options, outputDir } = props;

  return (
    <section className="panel track-selector">
      <h2>赛道选择</h2>
      <label className="form-field">
        <span>Combobox</span>
        <input
          list="track-options"
          value={inputValue}
          onChange={(event) => onInputChange(event.target.value)}
          placeholder="输入赛道 id 或从下拉选择"
        />
        <datalist id="track-options">
          {options.map((option) => (
            <option key={option.id} value={option.id}>
              {option.label}
            </option>
          ))}
        </datalist>
      </label>
      <div className="button-row">
        <button onClick={onLoadSelected}>加载选中赛道</button>
        <button onClick={onOpenFile}>从本地文件打开</button>
      </div>
      <dl className="meta-list">
        <div>
          <dt>输入目录</dt>
          <dd>{inputDir || '未配置'}</dd>
        </div>
        <div>
          <dt>输出提示目录</dt>
          <dd>{outputDir || '未配置'}</dd>
        </div>
      </dl>
      <p className="hint">说明：浏览器不能直接按路径读取本地目录，下拉项来自项目适配配置或脚本生成的 manifest。</p>
    </section>
  );
}
