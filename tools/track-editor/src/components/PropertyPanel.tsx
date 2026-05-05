import type { Cone, EntityTargetId, PathPoint, PathSegment, Pose3D, SegmentType, TrackData } from '../types/track';
import { getSegmentEndpoints, SEGMENT_REGISTRY, SUPPORTED_SEGMENT_TYPES } from '../domain/segments';
import { useEffect, useRef, useState } from 'react';

interface PropertyPanelProps {
  selectedId: EntityTargetId;
  selectedIds: EntityTargetId[];
  track: TrackData;
  onTrackNameChange: (value: string) => void;
  onStartPoseChange: (patch: Partial<Pose3D>) => void;
  onConeChange: (index: number, patch: Partial<Cone>) => void;
  onPathPointChange: (pointId: string, patch: Partial<PathPoint>) => void;
  onRenamePathPoint: (oldId: string, newId: string) => void;
  onPathSegmentChange: (segmentId: string, patch: Partial<PathSegment>) => void;
  onMovePathOrder: (segmentId: string, target: 'up' | 'down' | 'start' | 'end') => void;
  onRemovePathSegment: (segmentId: string) => void;
  onBatchConeChange: (patch: Partial<Cone>) => void;
  onBatchPathPointZChange: (z: number) => void;
  onRotateSelectedGroup: (angleRad: number) => void;
  notes: string[];
}

const POINT_ID_PATTERN = /^[a-zA-Z0-9_]+$/;

function NumberField(props: { label: string; value: number; onChange: (value: number) => void; step?: number }) {
  const { label, onChange, step = 0.1, value } = props;
  const inputRef = useRef<HTMLInputElement>(null);
  const [localValue, setLocalValue] = useState<string>(String(value));

  useEffect(() => {
    setLocalValue(String(value));
  }, [value]);

  const commitValue = () => {
    const nextValue = Number(localValue);
    if (Number.isFinite(nextValue) && nextValue !== value) {
      onChange(nextValue);
    }
  };

  const handleKeyDown = (event: React.KeyboardEvent<HTMLInputElement>) => {
    if (event.key === 'Enter') {
      inputRef.current?.blur();
    }
    if (event.key === 'Escape') {
      setLocalValue(String(value));
    }
  };

  return (
    <label className="form-field">
      <span>{label}</span>
      <input
        ref={inputRef}
        type="number"
        step={step}
        value={localValue}
        onChange={(event) => setLocalValue(event.target.value)}
        onBlur={commitValue}
        onKeyDown={handleKeyDown}
      />
    </label>
  );
}

function PathPointEditor(props: {
  pointId: string;
  point: PathPoint;
  existingPointIds: Set<string>;
  onPathPointChange: (pointId: string, patch: Partial<PathPoint>) => void;
  onRenamePathPoint: (oldId: string, newId: string) => void;
}) {
  const { existingPointIds, onPathPointChange, onRenamePathPoint, point, pointId } = props;
  const [renameInput, setRenameInput] = useState('');
  const [renameError, setRenameError] = useState<string | null>(null);

  useEffect(() => {
    setRenameInput('');
    setRenameError(null);
  }, [pointId]);

  const handleRename = () => {
    const trimmed = renameInput.trim();
    if (!POINT_ID_PATTERN.test(trimmed)) {
      setRenameError('Only letters, digits, and underscores allowed.');
      return;
    }
    if (trimmed === pointId) {
      setRenameError(null);
      setRenameInput('');
      return;
    }
    if (existingPointIds.has(trimmed)) {
      setRenameError(`Point "${trimmed}" already exists.`);
      return;
    }
    onRenamePathPoint(pointId, trimmed);
    setRenameInput('');
    setRenameError(null);
  };

  return (
    <>
      <label className="form-field">
        <span>ID</span>
        <span className="hint">{pointId}</span>
      </label>
      <div className="field-grid field-grid--single">
        <label className="form-field">
          <span>Rename</span>
          <div className="button-row" style={{ marginBottom: 0 }}>
            <input
              value={renameInput}
              placeholder="New ID"
              onChange={(event) => {
                setRenameInput(event.target.value);
                setRenameError(null);
              }}
              onKeyDown={(event) => {
                if (event.key === 'Enter') handleRename();
              }}
            />
            <button onClick={handleRename}>Rename</button>
          </div>
          {renameError && <span style={{ color: '#b54a4a', fontSize: '0.8rem' }}>{renameError}</span>}
        </label>
      </div>
      <div className="field-grid">
        <NumberField label="x" value={point.x} onChange={(value) => onPathPointChange(pointId, { x: value })} />
        <NumberField label="y" value={point.y} onChange={(value) => onPathPointChange(pointId, { y: value })} />
        <NumberField label="z" value={point.z ?? 0} onChange={(value) => onPathPointChange(pointId, { z: value })} />
      </div>
    </>
  );
}

function PathSegmentEditor(props: {
  segmentId: string;
  segment: PathSegment;
  onPathSegmentChange: (segmentId: string, patch: Partial<PathSegment>) => void;
  onMovePathOrder: (segmentId: string, target: 'up' | 'down' | 'start' | 'end') => void;
  onRemovePathSegment: (segmentId: string) => void;
}) {
  const { onMovePathOrder, onPathSegmentChange, onRemovePathSegment, segment, segmentId } = props;
  const [localPointIds, setLocalPointIds] = useState(segment.point_ids.join(', '));

  useEffect(() => {
    setLocalPointIds(segment.point_ids.join(', '));
  }, [segmentId, segment.point_ids]);

  const handleTypeChange = (type: SegmentType) => {
    onPathSegmentChange(segmentId, { type, point_ids: segment.point_ids } as Partial<PathSegment>);
  };

  const handlePointIdsChange = () => {
    const ids = localPointIds.split(',').map((s) => s.trim()).filter(Boolean);
    if (ids.length === 0) {
      return;
    }
    onPathSegmentChange(segmentId, { point_ids: ids as [string, string, ...string[]] });
  };

  const definition = SEGMENT_REGISTRY[segment.type];
  const expectedCount = definition
    ? 'max' in definition.pointCount
      ? `${definition.pointCount.max}`
      : `${definition.pointCount.min}+`
    : '?';

  return (
    <>
      <label className="form-field">
        <span>ID</span>
        <span className="hint">{segmentId}</span>
      </label>
      <label className="form-field">
        <span>Type</span>
        <select value={segment.type} onChange={(event) => handleTypeChange(event.target.value as SegmentType)}>
          {SUPPORTED_SEGMENT_TYPES.map((type) => (
            <option key={type} value={type}>
              {SEGMENT_REGISTRY[type].label}
            </option>
          ))}
        </select>
      </label>
      <label className="form-field">
        <span>
          Point IDs ({segment.point_ids.length}, expects {expectedCount})
        </span>
        <input
          value={localPointIds}
          onChange={(event) => setLocalPointIds(event.target.value)}
          onBlur={handlePointIdsChange}
          onKeyDown={(event) => {
            if (event.key === 'Enter') handlePointIdsChange();
          }}
        />
      </label>
      <div className="field-grid">
        <div className="button-row">
          <button onClick={() => onMovePathOrder(segmentId, 'start')}>Move to Start</button>
          <button onClick={() => onMovePathOrder(segmentId, 'up')}>Earlier</button>
          <button onClick={() => onMovePathOrder(segmentId, 'down')}>Later</button>
          <button onClick={() => onMovePathOrder(segmentId, 'end')}>Move to End</button>
        </div>
      </div>
      <div className="button-row">
        <button onClick={() => onRemovePathSegment(segmentId)} style={{ borderColor: '#b54a4a' }}>Remove Segment</button>
      </div>
    </>
  );
}

export function PropertyPanel(props: PropertyPanelProps) {
  const {
    notes,
    onBatchConeChange,
    onBatchPathPointZChange,
    onConeChange,
    onMovePathOrder,
    onPathPointChange,
    onPathSegmentChange,
    onRemovePathSegment,
    onRenamePathPoint,
    onRotateSelectedGroup,
    onStartPoseChange,
    onTrackNameChange,
    selectedId,
    selectedIds,
    track,
  } = props;

  const [batchPathPointZ, setBatchPathPointZ] = useState(0);
  const [batchRotateDeg, setBatchRotateDeg] = useState(0);

  const existingPointIds = new Set(Object.keys(track.path.points));

  const trackIsClosed = (() => {
    if (track.path.order.length === 0) return null;
    const firstSegmentId = track.path.order[0];
    const lastSegmentId = track.path.order[track.path.order.length - 1];
    const firstSegment = track.path.segments[firstSegmentId];
    const lastSegment = track.path.segments[lastSegmentId];
    if (!firstSegment || !lastSegment) return null;
    const firstStart = getSegmentEndpoints(firstSegment).startPointId;
    const lastEnd = getSegmentEndpoints(lastSegment).endPointId;
    return firstStart !== undefined && lastEnd !== undefined && firstStart === lastEnd;
  })();

  const pointCount = Object.keys(track.path.points).length;
  const segmentCount = Object.keys(track.path.segments).length;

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

  const renderTrackSummary = () => (
    <div className="multi-select-summary">
      <dl className="meta-list">
        <div>
          <dt>Path Points</dt>
          <dd>{pointCount}</dd>
        </div>
        <div>
          <dt>Path Segments</dt>
          <dd>
            {segmentCount} ({track.path.order.length} in order)
          </dd>
        </div>
        <div>
          <dt>Status</dt>
          <dd>
            {trackIsClosed === null ? 'No segments' : trackIsClosed ? <span className="success-text">Closed (loop)</span> : 'Open'}
          </dd>
        </div>
      </dl>
    </div>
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

  const renderBatchPathPointFields = (pointIds: string[]) => (
    <div className="multi-select-summary">
      <p>已选择 {pointIds.length} 个 path point。</p>
      <div className="field-grid">
        <NumberField label="批量 z" value={batchPathPointZ} onChange={(value) => setBatchPathPointZ(value)} />
      </div>
      <div className="button-row">
        <button onClick={() => onBatchPathPointZChange(batchPathPointZ)}>应用到选中 PathPoint</button>
        <button onClick={() => onRotateSelectedGroup((batchRotateDeg * Math.PI) / 180)}>旋转选中 PathPoint</button>
      </div>
      <div className="field-grid">
        <NumberField label="批量旋转角度（deg）" value={batchRotateDeg} onChange={(value) => setBatchRotateDeg(value)} />
      </div>
    </div>
  );

  let selectionTitle = '赛道整体';
  let selectionContent = (
    <>
      {renderTrackFields()}
      {renderTrackSummary()}
    </>
  );

  if (selectedIds.length > 1) {
    const coneCount = selectedIds.filter((item) => item.startsWith('cone:')).length;
    const pathPointCount = selectedIds.filter((item) => item.startsWith('path_point:')).length;
    const pathSegmentCount = selectedIds.filter((item) => item.startsWith('path_segment:')).length;
    const coneIndexes = selectedIds.filter((item): item is `cone:${number}` => item.startsWith('cone:')).map((item) => Number(item.split(':')[1]));
    const selectedPathPointIds = selectedIds
      .filter((item): item is `path_point:${string}` => item.startsWith('path_point:'))
      .map((item) => item.slice('path_point:'.length));

    selectionTitle = `批量选择（${selectedIds.length} 个对象）`;

    if (coneCount > 0 && pathPointCount === 0 && pathSegmentCount === 0) {
      selectionContent = renderBatchConeFields(coneIndexes);
    } else if (pathPointCount > 0 && coneCount === 0 && pathSegmentCount === 0) {
      selectionContent = renderBatchPathPointFields(selectedPathPointIds);
    } else {
      selectionContent = (
        <div className="multi-select-summary">
          <p>当前已框选多个对象。</p>
          <ul>
            {coneCount > 0 && <li>cones：{coneCount}</li>}
            {pathPointCount > 0 && <li>path points：{pathPointCount}</li>}
            {pathSegmentCount > 0 && <li>path segments：{pathSegmentCount}</li>}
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
  } else if (selectedId.startsWith('path_point:')) {
    const pointId = selectedId.slice('path_point:'.length);
    const point = track.path.points[pointId];
    selectionTitle = `Path Point: ${pointId}`;
    selectionContent = point ? (
      <PathPointEditor
        pointId={pointId}
        point={point}
        existingPointIds={existingPointIds}
        onPathPointChange={onPathPointChange}
        onRenamePathPoint={onRenamePathPoint}
      />
    ) : (
      <p>未找到当前 path point。</p>
    );
  } else if (selectedId.startsWith('path_segment:')) {
    const segmentId = selectedId.slice('path_segment:'.length);
    const segment = track.path.segments[segmentId];
    selectionTitle = `Path Segment: ${segmentId}`;
    selectionContent = segment ? (
      <PathSegmentEditor
        segmentId={segmentId}
        segment={segment}
        onPathSegmentChange={onPathSegmentChange}
        onMovePathOrder={onMovePathOrder}
        onRemovePathSegment={onRemovePathSegment}
      />
    ) : (
      <p>未找到当前 path segment。</p>
    );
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
