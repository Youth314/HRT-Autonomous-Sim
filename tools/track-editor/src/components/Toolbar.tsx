import type { ActiveTool } from '../store/editorReducer';
import { useState } from 'react';
import type { SegmentType, SelectionFilter } from '../types/track';

interface ToolbarProps {
  activeTool: ActiveTool;
  onSelectTool: (tool: ActiveTool) => void;
  onCreateNew: () => void;
  onOpenFile: () => void;
  onSave: () => void;
  onSaveInPlace: () => void;
  onSetWorkingDir: () => void;
  onUndo: () => void;
  onRedo: () => void;
  onCopySelection: () => void;
  onPasteSelection: () => void;
  canPaste: boolean;
  selectionFilter: SelectionFilter;
  onSelectionFilterChange: (filter: SelectionFilter) => void;
  gridSnapEnabled: boolean;
  gridSnapSize: number;
  showConeLabels: boolean;
  onToggleGridSnap: (enabled: boolean) => void;
  onGridSnapSizeChange: (size: number) => void;
  onToggleConeLabels: (enabled: boolean) => void;
  onDeleteSelected: () => void;
  onAddCone: () => void;
  onAddPathPoint: () => void;
  onAddPathSegment: (segmentType: SegmentType) => void;
  canUndo: boolean;
  canRedo: boolean;
  statusMessage: string;
}

const tools: ActiveTool[] = ['select', 'add_cone', 'add_path_point'];

const toolLabels: Record<ActiveTool, string> = {
  select: '选择 [1]',
  pan: '平移（中键）',
  add_cone: '点按加 Cone [2]',
  add_path_point: '点按加 Path Point [3]',
};

const segmentButtons: Array<{ type: SegmentType; label: string }> = [
  { type: 'line', label: '新增 Line Segment' },
  { type: 'arc', label: '新增 Arc Segment' },
  { type: 'bezier', label: '新增 Bezier Segment' },
];

export function Toolbar(props: ToolbarProps) {
  const { activeTool, canPaste, canRedo, canUndo, gridSnapEnabled, gridSnapSize, onAddCone, onAddPathPoint, onAddPathSegment, onCopySelection, onCreateNew, onDeleteSelected, onGridSnapSizeChange, onOpenFile, onPasteSelection, onRedo, onSave, onSaveInPlace, onSelectTool, onSelectionFilterChange, onSetWorkingDir, onToggleConeLabels, onToggleGridSnap, onUndo, selectionFilter, showConeLabels, statusMessage } = props;
  const [advancedOpen, setAdvancedOpen] = useState(false);

  return (
    <header className="toolbar">
      <div className="toolbar__main">
        <section className="toolbar__section">
          <span className="toolbar__section-title">文件</span>
          <div className="toolbar__group">
            <button onClick={onCreateNew}>新建</button>
            <button onClick={onSetWorkingDir}>📁 工作目录</button>
            <button onClick={onOpenFile}>打开 JSON</button>
            <button onClick={onSaveInPlace}>保存</button>
            <button onClick={onSave}>导出 JSON</button>
          </div>
        </section>

        <section className="toolbar__section">
          <span className="toolbar__section-title">编辑</span>
          <div className="toolbar__group">
            <button onClick={onUndo} disabled={!canUndo}>撤销</button>
            <button onClick={onRedo} disabled={!canRedo}>重做</button>
            <button onClick={onCopySelection}>复制选中</button>
            <button onClick={onPasteSelection} disabled={!canPaste}>粘贴</button>
            <button onClick={onDeleteSelected}>删除选中</button>
          </div>
        </section>

        <section className="toolbar__section">
          <span className="toolbar__section-title">工具</span>
          <div className="toolbar__group">
            {tools.map((tool) => (
              <button
                key={tool}
                className={tool === activeTool ? 'is-active' : ''}
                onClick={() => onSelectTool(tool)}
              >
                {toolLabels[tool]}
              </button>
            ))}
          </div>
        </section>

        <section className="toolbar__section">
          <span className="toolbar__section-title">对象</span>
          <div className="toolbar__group">
            <button onClick={onAddCone}>新增 Cone</button>
            <button onClick={onAddPathPoint}>新增 Path Point</button>
            {segmentButtons.map((button) => (
              <button key={button.type} onClick={() => onAddPathSegment(button.type)}>{button.label}</button>
            ))}
          </div>
        </section>

        <section className="toolbar__section">
          <span className="toolbar__section-title">框选过滤</span>
          <div className="toolbar__group">
            <label className="toolbar__select-field">
              <span>对象类型</span>
              <select value={selectionFilter} onChange={(event) => onSelectionFilterChange(event.target.value as SelectionFilter)}>
                <option value="all">全部</option>
                <option value="cone">仅 cone</option>
                <option value="path_point">仅 path_point</option>
                <option value="path_segment">仅 path_segment</option>
              </select>
            </label>
          </div>
        </section>

        <details className="toolbar__advanced" open={advancedOpen} onToggle={(event) => setAdvancedOpen((event.currentTarget as HTMLDetailsElement).open)}>
          <summary>高级设置</summary>
          <div className="toolbar__advanced-content">
            <label className="toolbar__checkbox">
              <input type="checkbox" checked={gridSnapEnabled} onChange={(event) => onToggleGridSnap(event.target.checked)} />
              <span>网格吸附</span>
            </label>
            <label className="toolbar__checkbox">
              <input type="checkbox" checked={showConeLabels} onChange={(event) => onToggleConeLabels(event.target.checked)} />
              <span>显示 Cone 名称</span>
            </label>
            <label className="toolbar__number-field">
              <span>网格大小</span>
              <input
                type="number"
                min="0.1"
                step="0.1"
                value={gridSnapSize}
                onChange={(event) => onGridSnapSizeChange(Number(event.target.value))}
              />
            </label>
            <div className="toolbar__hint">画布交互：左键框选 / 对象操作，中键平移，滚轮缩放。</div>
          </div>
        </details>
      </div>
      <div className="toolbar__status">{statusMessage}</div>
    </header>
  );
}
