import type { Cone, EntityTargetId, Point3D, Pose3D, TrackData } from '../types/track';
import { useState } from 'react';

interface PropertyPanelProps {
  selectedId: EntityTargetId;
  selectedIds: EntityTargetId[];
  track: TrackData;
  onTrackNameChange: (value: string) => void;
  onStartPoseChange: (patch: Partial<Pose3D>) => void;
  onConeChange: (index: number, patch: Partial<Cone>) => void;
  onMidPointChange: (index: number, patch: Partial<Point3D>) => void;
  onBatchConeChange: (patch: Partial<Cone>) => void;
  onBatchMidPointChange: (patch: Partial<Point3D>) => void;
  onRotateSelectedGroup: (angleRad: number) => void;
  notes: string[];
}

function NumberField(props: { label: string; value: number; onChange: (value: number) => void; step?: number }) {
  const { label, onChange, step = 0.1, value } = props;
  return (
    <label className="form-field">
      <span>{label}</span>
      <input type="number" step={step} value={Number.isFinite(value) ? value : 0} onChange={(event) => onChange(Number(event.target.value))} />
    </label>
  );
}

export function PropertyPanel(props: PropertyPanelProps) {
  const { notes, onBatchConeChange, onBatchMidPointChange, onConeChange, onMidPointChange, onRotateSelectedGroup, onStartPoseChange, onTrackNameChange, selectedId, selectedIds, track } = props;
  const [batchMidPointZ, setBatchMidPointZ] = useState(0);
  const [batchRotateDeg, setBatchRotateDeg] = useState(0);

  const renderTrackFields = () => (
    <>
      <label className="form-field">
        <span>track_name</span>
        <input value={track.track_name} onChange={(event) => onTrackNameChange(event.target.value)} />
      </label>
      <div className="field-grid">
        <NumberField label="start_pose.x" value={track.start_pose.x} onChange={(value) => onStartPoseChange({ x: value })} />
        <NumberField label="start_pose.y" value={track.start_pose.y} onChange={(value) => onStartPoseChange({ y: value })} />
        <NumberField label="start_pose.z" value={track.start_pose.z} onChange={(value) => onStartPoseChange({ z: value })} />
        <NumberField label="roll" value={track.start_pose.roll} onChange={(value) => onStartPoseChange({ roll: value })} />
        <NumberField label="pitch" value={track.start_pose.pitch} onChange={(value) => onStartPoseChange({ pitch: value })} />
        <NumberField label="yaw" value={track.start_pose.yaw} onChange={(value) => onStartPoseChange({ yaw: value })} />
      </div>
    </>
  );

  const renderConeFields = (index: number, cone: Cone) => (
    <>
      <div className="field-grid field-grid--single">
        <label className="form-field">
          <span>name</span>
          <input value={cone.name} onChange={(event) => onConeChange(index, { name: event.target.value })} />
        </label>
        <label className="form-field">
          <span>color</span>
          <select value={cone.color} onChange={(event) => onConeChange(index, { color: event.target.value as Cone['color'] })}>
            <option value="blue">blue</option>
            <option value="red">red</option>
            <option value="yellow">yellow</option>
          </select>
        </label>
        <label className="form-field">
          <span>size</span>
          <select value={cone.size} onChange={(event) => onConeChange(index, { size: event.target.value as Cone['size'] })}>
            <option value="small">small</option>
            <option value="big">big</option>
          </select>
        </label>
      </div>
      <div className="field-grid">
        <NumberField label="x" value={cone.x} onChange={(value) => onConeChange(index, { x: value })} />
        <NumberField label="y" value={cone.y} onChange={(value) => onConeChange(index, { y: value })} />
        <NumberField label="z" value={cone.z} onChange={(value) => onConeChange(index, { z: value })} />
        <NumberField label="roll" value={cone.roll} onChange={(value) => onConeChange(index, { roll: value })} />
        <NumberField label="pitch" value={cone.pitch} onChange={(value) => onConeChange(index, { pitch: value })} />
        <NumberField label="yaw" value={cone.yaw} onChange={(value) => onConeChange(index, { yaw: value })} />
      </div>
    </>
  );

  const renderMidPointFields = (index: number, point: Point3D) => (
    <div className="field-grid">
      <NumberField label="x" value={point.x} onChange={(value) => onMidPointChange(index, { x: value })} />
      <NumberField label="y" value={point.y} onChange={(value) => onMidPointChange(index, { y: value })} />
      <NumberField label="z" value={point.z} onChange={(value) => onMidPointChange(index, { z: value })} />
    </div>
  );

  const renderBatchConeFields = (indexes: number[]) => (
    <div className="multi-select-summary">
      <p>当前已选择 {indexes.length} 个 cone，可以批量修改下列属性。</p>
      <div className="field-grid field-grid--single">
        <label className="form-field">
          <span>批量 color</span>
          <select defaultValue="" onChange={(event) => event.target.value && onBatchConeChange({ color: event.target.value as Cone['color'] })}>
            <option value="">请选择</option>
            <option value="blue">blue</option>
            <option value="red">red</option>
            <option value="yellow">yellow</option>
          </select>
        </label>
        <label className="form-field">
          <span>批量 size</span>
          <select defaultValue="" onChange={(event) => event.target.value && onBatchConeChange({ size: event.target.value as Cone['size'] })}>
            <option value="">请选择</option>
            <option value="small">small</option>
            <option value="big">big</option>
          </select>
        </label>
      </div>
      <div className="field-grid">
        <NumberField label="批量旋转角度（deg）" value={batchRotateDeg} onChange={(value) => setBatchRotateDeg(value)} />
      </div>
      <div className="button-row">
        <button onClick={() => onRotateSelectedGroup((batchRotateDeg * Math.PI) / 180)}>旋转选中 Cone</button>
      </div>
    </div>
  );

  const renderBatchMidPointFields = (indexes: number[]) => (
    <div className="multi-select-summary">
      <p>当前已选择 {indexes.length} 个 mid_point，可以批量修改公共字段。</p>
      <div className="field-grid">
        <NumberField label="批量 z" value={batchMidPointZ} onChange={(value) => setBatchMidPointZ(value)} />
      </div>
      <div className="button-row">
        <button onClick={() => onBatchMidPointChange({ z: batchMidPointZ })}>应用到选中 MidPoint</button>
        <button onClick={() => onRotateSelectedGroup((batchRotateDeg * Math.PI) / 180)}>旋转选中 MidPoint</button>
      </div>
      <div className="field-grid">
        <NumberField label="批量旋转角度（deg）" value={batchRotateDeg} onChange={(value) => setBatchRotateDeg(value)} />
      </div>
    </div>
  );

  let selectionTitle = '赛道整体';
  let selectionContent = renderTrackFields();

  if (selectedIds.length > 1) {
    const coneCount = selectedIds.filter((item) => item.startsWith('cone:')).length;
    const midPointCount = selectedIds.filter((item) => item.startsWith('mid_point:')).length;
    const coneIndexes = selectedIds.filter((item): item is `cone:${number}` => item.startsWith('cone:')).map((item) => Number(item.split(':')[1]));
    const midPointIndexes = selectedIds.filter((item): item is `mid_point:${number}` => item.startsWith('mid_point:')).map((item) => Number(item.split(':')[1]));

    selectionTitle = `批量选择（${selectedIds.length} 个对象）`;

    if (coneCount > 0 && midPointCount === 0) {
      selectionContent = renderBatchConeFields(coneIndexes);
    } else if (midPointCount > 0 && coneCount === 0) {
      selectionContent = renderBatchMidPointFields(midPointIndexes);
    } else {
      selectionContent = (
        <div className="multi-select-summary">
          <p>当前已框选多个对象。</p>
          <ul>
            <li>cones：{coneCount}</li>
            <li>mid_points：{midPointCount}</li>
          </ul>
          <div className="field-grid">
            <NumberField label="批量旋转角度（deg）" value={batchRotateDeg} onChange={(value) => setBatchRotateDeg(value)} />
          </div>
          <div className="button-row">
            <button onClick={() => onRotateSelectedGroup((batchRotateDeg * Math.PI) / 180)}>旋转整组选中对象</button>
          </div>
          <p>混合选择时暂不支持批量属性编辑，但仍支持整组旋转、拖动与删除。</p>
        </div>
      );
    }
  } else if (selectedId === 'start_pose') {
    selectionTitle = '起点 start_pose';
    selectionContent = renderTrackFields();
  } else if (selectedId.startsWith('cone:')) {
    const index = Number(selectedId.split(':')[1]);
    const cone = track.cones[index];
    selectionTitle = `Cone #${index + 1}`;
    selectionContent = cone ? renderConeFields(index, cone) : <p>未找到当前 cone。</p>;
  } else if (selectedId.startsWith('mid_point:')) {
    const index = Number(selectedId.split(':')[1]);
    const point = track.mid_points?.[index];
    selectionTitle = `MidPoint #${index + 1}`;
    selectionContent = point ? renderMidPointFields(index, point) : <p>未找到当前 mid_point。</p>;
  }

  return (
    <section className="panel property-panel">
      <h2>{selectionTitle}</h2>
      {selectionContent}
      <div className="notes-block">
        <h3>配置说明</h3>
        <ul>
          {notes.map((note) => (
            <li key={note}>{note}</li>
          ))}
        </ul>
      </div>
    </section>
  );
}
