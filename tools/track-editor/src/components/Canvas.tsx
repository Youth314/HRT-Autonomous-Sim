import { useMemo, useRef, useState } from 'react';
import type { PointerEvent as ReactPointerEvent } from 'react';

import { cloneTrackData, rotateSelection } from '../domain/operations';
import type { EntityTargetId, SelectionFilter, TrackData } from '../types/track';
import { clampScale, coneRadius, poseArrowEnd, snapPoint, snapScalar, screenToWorld, worldToScreen, type ScreenPoint, type ViewportState } from '../utils/geometry';

type EntityType = 'start_pose' | 'cone' | 'mid_point';
type MovableTargetId = 'start_pose' | `cone:${number}` | `mid_point:${number}`;
type SelectedPoint = { targetId: MovableTargetId; x: number; y: number };

interface DragEntity {
  targetId: MovableTargetId;
  x: number;
  y: number;
}

interface DragState {
  entities: DragEntity[];
  pointerStartWorld: { x: number; y: number; z: number };
}

interface RotationDragState {
  baseTrack: TrackData;
  selectedIds: EntityTargetId[];
  origin: { x: number; y: number };
  startAngle: number;
}

interface SelectionBoxState {
  start: ScreenPoint;
  current: ScreenPoint;
  additive: boolean;
}

interface CanvasProps {
  track: TrackData;
  selectedIds: EntityTargetId[];
  selectionFilter: SelectionFilter;
  activeTool: 'select' | 'pan' | 'add_cone' | 'add_mid_point';
  gridSnapEnabled: boolean;
  gridSnapSize: number;
  showConeLabels: boolean;
  viewport: ViewportState;
  onBeginMoveBatch: () => void;
  onEndMoveBatch: () => void;
  onViewportChange: (viewport: ViewportState) => void;
  onSelectEntity: (id: 'track' | 'start_pose' | `cone:${number}` | `mid_point:${number}`) => void;
  onSelectEntities: (ids: EntityTargetId[]) => void;
  onMoveStartPose: (x: number, y: number) => void;
  onMoveCone: (index: number, x: number, y: number) => void;
  onMoveMidPoint: (index: number, x: number, y: number) => void;
  onMoveSelection: (updates: Array<{ targetId: 'start_pose' | `cone:${number}` | `mid_point:${number}`; x: number; y: number }>) => void;
  onPreviewTrack: (track: TrackData) => void;
  onAddConeAt: (x: number, y: number) => void;
  onAddMidPointAt: (x: number, y: number) => void;
}

const width = 900;
const height = 680;

function coneColorToFill(color: TrackData['cones'][number]['color']): string {
  switch (color) {
    case 'red':
      return '#ff5d5d';
    case 'blue':
      return '#5da7ff';
    case 'yellow':
      return '#f2d13d';
    default:
      return '#8c8c8c';
  }
}

export function Canvas(props: CanvasProps) {
  const {
    activeTool,
    gridSnapEnabled,
    gridSnapSize,
    onBeginMoveBatch,
    onAddConeAt,
    onAddMidPointAt,
    onEndMoveBatch,
    onMoveCone,
    onMoveMidPoint,
    onMoveSelection,
    onPreviewTrack,
    onMoveStartPose,
    onSelectEntity,
    onSelectEntities,
    onViewportChange,
    selectedIds,
    selectionFilter,
    track,
    viewport,
    showConeLabels,
  } = props;
  const svgRef = useRef<SVGSVGElement | null>(null);
  const [dragState, setDragState] = useState<DragState | null>(null);
  const [rotationDragState, setRotationDragState] = useState<RotationDragState | null>(null);
  const [panStart, setPanStart] = useState<ScreenPoint | null>(null);
  const [selectionBox, setSelectionBox] = useState<SelectionBoxState | null>(null);

  const startArrowEnd = useMemo(() => poseArrowEnd(track.start_pose), [track.start_pose]);

  const maybeSnapPoint = (point: { x: number; y: number; z: number }) => (gridSnapEnabled ? snapPoint(point, gridSnapSize) : point);

  const resolveSnappedPositions = (entities: DragEntity[], deltaX: number, deltaY: number) => {
    if (entities.length === 0) {
      return [];
    }

    if (!gridSnapEnabled) {
      return entities.map((entity) => ({
        targetId: entity.targetId,
        x: entity.x + deltaX,
        y: entity.y + deltaY,
      }));
    }

    const anchor = entities[0];
    const snappedDeltaX = snapScalar(anchor.x + deltaX, gridSnapSize) - anchor.x;
    const snappedDeltaY = snapScalar(anchor.y + deltaY, gridSnapSize) - anchor.y;

    return entities.map((entity) => ({
      targetId: entity.targetId,
      x: entity.x + snappedDeltaX,
      y: entity.y + snappedDeltaY,
    }));
  };

  const getSvgPointFromClient = (clientX: number, clientY: number): ScreenPoint => {
    const svg = svgRef.current;
    if (!svg) {
      return { x: width * 0.5, y: height * 0.5 };
    }

    const point = svg.createSVGPoint();
    point.x = clientX;
    point.y = clientY;

    const transform = svg.getScreenCTM();
    if (!transform) {
      return { x: width * 0.5, y: height * 0.5 };
    }

    const svgPoint = point.matrixTransform(transform.inverse());
    return { x: svgPoint.x, y: svgPoint.y };
  };

  const getWorldFromEvent = (event: ReactPointerEvent<SVGSVGElement | SVGCircleElement | SVGGElement>) => {
    const svgPoint = getSvgPointFromClient(event.clientX, event.clientY);
    return screenToWorld(svgPoint, width, height, viewport);
  };

  const buildDragEntities = (clickedType: EntityType, clickedIndex: number | undefined): DragEntity[] => {
    const isPartOfCurrentSelection =
      clickedType === 'start_pose'
        ? selectedIds.includes('start_pose')
        : selectedIds.includes(`${clickedType}:${clickedIndex ?? 0}` as EntityTargetId);

    const selectionSource: MovableTargetId[] =
      clickedType === 'start_pose'
        ? ['start_pose']
        : isPartOfCurrentSelection && selectedIds.length > 1
          ? selectedIds.filter((item): item is MovableTargetId => item !== 'track')
          : [`${clickedType}:${clickedIndex ?? 0}` as MovableTargetId];

    return selectionSource.flatMap((targetId): DragEntity[] => {
      if (targetId === 'start_pose') {
        return [{ targetId, x: track.start_pose.x, y: track.start_pose.y } satisfies DragEntity];
      }
      if (targetId.startsWith('cone:')) {
        const index = Number(targetId.split(':')[1]);
        const cone = track.cones[index];
        return cone ? [{ targetId, x: cone.x, y: cone.y } satisfies DragEntity] : [];
      }
      if (targetId.startsWith('mid_point:')) {
        const index = Number(targetId.split(':')[1]);
        const point = track.mid_points?.[index];
        return point ? [{ targetId, x: point.x, y: point.y } satisfies DragEntity] : [];
      }
      return [];
    });
  };

  const collectSelectionIds = (box: SelectionBoxState): EntityTargetId[] => {
    const left = Math.min(box.start.x, box.current.x);
    const right = Math.max(box.start.x, box.current.x);
    const top = Math.min(box.start.y, box.current.y);
    const bottom = Math.max(box.start.y, box.current.y);

    const ids: EntityTargetId[] = [];

    track.cones.forEach((cone, index) => {
      if (selectionFilter === 'mid_point') {
        return;
      }
      const point = worldToScreen(cone, width, height, viewport);
      if (point.x >= left && point.x <= right && point.y >= top && point.y <= bottom) {
        ids.push(`cone:${index}`);
      }
    });

    track.mid_points?.forEach((pointData, index) => {
      if (selectionFilter === 'cone') {
        return;
      }
      const point = worldToScreen(pointData, width, height, viewport);
      if (point.x >= left && point.x <= right && point.y >= top && point.y <= bottom) {
        ids.push(`mid_point:${index}`);
      }
    });

    return ids;
  };

  const collectSelectedPoints = () => {
    const rotatableIds = selectedIds.filter((targetId): targetId is MovableTargetId => targetId !== 'track');

    return rotatableIds.flatMap((targetId): SelectedPoint[] => {
      if (targetId === 'start_pose') {
        return [{ targetId, x: track.start_pose.x, y: track.start_pose.y }];
      }
      if (targetId.startsWith('cone:')) {
        const index = Number(targetId.split(':')[1]);
        const cone = track.cones[index];
        return cone ? [{ targetId, x: cone.x, y: cone.y }] : [];
      }
      if (targetId.startsWith('mid_point:')) {
        const index = Number(targetId.split(':')[1]);
        const point = track.mid_points?.[index];
        return point ? [{ targetId, x: point.x, y: point.y }] : [];
      }
      return [];
    });
  };

  const selectedPoints = collectSelectedPoints();

  const selectionBounds = useMemo(() => {
    if (selectedPoints.length === 0) {
      return null;
    }
    const minX = Math.min(...selectedPoints.map((item) => item.x));
    const maxX = Math.max(...selectedPoints.map((item) => item.x));
    const minY = Math.min(...selectedPoints.map((item) => item.y));
    const maxY = Math.max(...selectedPoints.map((item) => item.y));
    return {
      minX,
      maxX,
      minY,
      maxY,
      centerX: (minX + maxX) * 0.5,
      centerY: (minY + maxY) * 0.5,
    };
  }, [selectedPoints]);

  const startRotate = (event: ReactPointerEvent<SVGCircleElement>) => {
    event.stopPropagation();
    event.preventDefault();

    if (event.button !== 0 || !selectionBounds || selectedPoints.length === 0) {
      return;
    }

    const world = getWorldFromEvent(event);
    const startAngle = Math.atan2(world.y - selectionBounds.centerY, world.x - selectionBounds.centerX);

    onBeginMoveBatch();
    setRotationDragState({
      baseTrack: cloneTrackData(track),
      selectedIds: [...selectedIds],
      origin: { x: selectionBounds.centerX, y: selectionBounds.centerY },
      startAngle,
    });
  };

  const handleBackgroundPointerDown = (event: ReactPointerEvent<SVGSVGElement>) => {
    if (event.button === 1) {
      event.preventDefault();
      setPanStart({ x: event.clientX, y: event.clientY });
      return;
    }

    if (event.button !== 0) {
      return;
    }

    if (activeTool === 'add_cone' || activeTool === 'add_mid_point') {
      const world = maybeSnapPoint(getWorldFromEvent(event));
      if (activeTool === 'add_cone') {
        onAddConeAt(world.x, world.y);
      } else {
        onAddMidPointAt(world.x, world.y);
      }
      return;
    }

    const start = getSvgPointFromClient(event.clientX, event.clientY);
    setSelectionBox({ start, current: start, additive: event.shiftKey });
  };

  const startDrag = (
    event: ReactPointerEvent<SVGCircleElement | SVGGElement>,
    entityType: EntityType,
    entityIndex: number | undefined,
    entityX: number,
    entityY: number,
  ) => {
    event.stopPropagation();

    if (event.button === 1) {
      event.preventDefault();
      setPanStart({ x: event.clientX, y: event.clientY });
      return;
    }

    if (event.button !== 0) {
      return;
    }

    const clickedId = entityType === 'start_pose' ? 'start_pose' : (`${entityType}:${entityIndex ?? 0}` as `cone:${number}` | `mid_point:${number}`);
    const dragEntities = buildDragEntities(entityType, entityIndex);
    onSelectEntities(dragEntities.map((item) => item.targetId));

    const world = getWorldFromEvent(event);
    onBeginMoveBatch();
    setDragState({
      entities: dragEntities.length > 0 ? dragEntities : [{ targetId: clickedId, x: entityX, y: entityY }],
      pointerStartWorld: world,
    });
  };

  const handlePointerMove = (event: React.PointerEvent<SVGSVGElement>) => {
    if (panStart) {
      const dx = event.clientX - panStart.x;
      const dy = event.clientY - panStart.y;
      onViewportChange({ ...viewport, panX: viewport.panX + dx, panY: viewport.panY + dy });
      setPanStart({ x: event.clientX, y: event.clientY });
      return;
    }

    if (selectionBox) {
      setSelectionBox((current) =>
        current
          ? {
              ...current,
              current: getSvgPointFromClient(event.clientX, event.clientY),
            }
          : current,
      );
      return;
    }

    if (rotationDragState) {
      const world = getWorldFromEvent(event);
      const currentAngle = Math.atan2(world.y - rotationDragState.origin.y, world.x - rotationDragState.origin.x);
      const deltaAngle = currentAngle - rotationDragState.startAngle;
      const rotatedTrack = rotateSelection(rotationDragState.baseTrack, {
        selectedIds: rotationDragState.selectedIds,
        angleRad: deltaAngle,
        origin: rotationDragState.origin,
      });
      onPreviewTrack(rotatedTrack);
      return;
    }

    if (!dragState) {
      return;
    }

    const world = getWorldFromEvent(event);
    const deltaX = world.x - dragState.pointerStartWorld.x;
    const deltaY = world.y - dragState.pointerStartWorld.y;
    const updates = resolveSnappedPositions(dragState.entities, deltaX, deltaY);

    if (dragState.entities.length === 1) {
      const [entity] = updates;
      const nextX = entity.x;
      const nextY = entity.y;
      if (entity.targetId === 'start_pose') {
        onMoveStartPose(nextX, nextY);
        return;
      }
      if (entity.targetId.startsWith('cone:')) {
        const index = Number(entity.targetId.split(':')[1]);
        onMoveCone(index, nextX, nextY);
        return;
      }
      if (entity.targetId.startsWith('mid_point:')) {
        const index = Number(entity.targetId.split(':')[1]);
        onMoveMidPoint(index, nextX, nextY);
      }
      return;
    }

    onMoveSelection(updates);
  };

  const handlePointerUp = () => {
    if (dragState) {
      onEndMoveBatch();
    }
    if (rotationDragState) {
      onEndMoveBatch();
    }
    if (selectionBox) {
      const distanceX = Math.abs(selectionBox.current.x - selectionBox.start.x);
      const distanceY = Math.abs(selectionBox.current.y - selectionBox.start.y);
      if (distanceX < 4 && distanceY < 4) {
        onSelectEntity('track');
      } else {
        const selectionIds = collectSelectionIds(selectionBox);
        if (selectionBox.additive) {
          const merged = Array.from(new Set([...selectedIds, ...selectionIds])).filter((item): item is EntityTargetId => item !== 'track');
          onSelectEntities(merged);
        } else {
          onSelectEntities(selectionIds);
        }
      }
    }

    setDragState(null);
    setRotationDragState(null);
    setPanStart(null);
    setSelectionBox(null);
  };

  const handleWheel = (event: React.WheelEvent<SVGSVGElement>) => {
    event.preventDefault();
    event.stopPropagation();

    const pointer = getSvgPointFromClient(event.clientX, event.clientY);
    const world = screenToWorld(pointer, width, height, viewport);
    const nextScale = clampScale(viewport.scale * (event.deltaY > 0 ? 0.92 : 1.08));

    if (nextScale === viewport.scale) {
      return;
    }

    const nextPanX = pointer.x - width * 0.5 - world.x * nextScale;
    const nextPanY = pointer.y - height * 0.5 + world.y * nextScale;

    onViewportChange({
      scale: nextScale,
      panX: nextPanX,
      panY: nextPanY,
    });
  };

  const startPoint = worldToScreen(track.start_pose, width, height, viewport);
  const arrowPoint = worldToScreen(startArrowEnd, width, height, viewport);
  const selectionRect = selectionBounds
    ? {
        topLeft: worldToScreen({ x: selectionBounds.minX, y: selectionBounds.maxY, z: 0 }, width, height, viewport),
        bottomRight: worldToScreen({ x: selectionBounds.maxX, y: selectionBounds.minY, z: 0 }, width, height, viewport),
        rotateOrigin: worldToScreen({ x: selectionBounds.centerX, y: selectionBounds.centerY, z: 0 }, width, height, viewport),
      }
    : null;
  const rotateHandle = selectionRect
    ? {
        x: selectionRect.rotateOrigin.x,
        y: selectionRect.topLeft.y - 28,
      }
    : null;

  return (
    <section className="canvas-panel panel">
      <div className="canvas-panel__header">
        <h2>平面编辑区</h2>
        <p>左键拖拽对象；空白处拖拽平移；滚轮缩放；起点带方向箭头。</p>
      </div>
      <svg
        ref={svgRef}
        className="editor-canvas"
        viewBox={`0 0 ${width} ${height}`}
        onPointerDown={handleBackgroundPointerDown}
        onPointerMove={handlePointerMove}
        onPointerUp={handlePointerUp}
        onPointerLeave={handlePointerUp}
        onWheel={handleWheel}
        onContextMenu={(event) => event.preventDefault()}
      >
        <defs>
          <pattern id="grid" width={viewport.scale} height={viewport.scale} patternUnits="userSpaceOnUse">
            <path d={`M ${viewport.scale} 0 L 0 0 0 ${viewport.scale}`} fill="none" stroke="#1f2a44" strokeWidth="0.5" />
          </pattern>
        </defs>
        <rect width={width} height={height} fill="#0b1020" />
        <rect width={width} height={height} fill="url(#grid)" opacity="0.35" />
        <line x1={0} y1={height * 0.5 + viewport.panY} x2={width} y2={height * 0.5 + viewport.panY} stroke="#35507a" strokeDasharray="6 6" />
        <line x1={width * 0.5 + viewport.panX} y1={0} x2={width * 0.5 + viewport.panX} y2={height} stroke="#35507a" strokeDasharray="6 6" />

        <g>
          <line x1={startPoint.x} y1={startPoint.y} x2={arrowPoint.x} y2={arrowPoint.y} stroke="#ffffff" strokeWidth={2} />
          <circle
            cx={startPoint.x}
            cy={startPoint.y}
            r={selectedIds.includes('start_pose') ? 10 : 8}
            fill="#8affc1"
            stroke="#ffffff"
            strokeWidth={selectedIds.includes('start_pose') ? 3 : 1.5}
            onPointerDown={(event) => startDrag(event, 'start_pose', undefined, track.start_pose.x, track.start_pose.y)}
          />
        </g>

        {track.mid_points?.map((point, index) => {
          const screen = worldToScreen(point, width, height, viewport);
          const isSelected = selectedIds.includes(`mid_point:${index}`);
          return (
            <circle
              key={`mid-${index}`}
              cx={screen.x}
              cy={screen.y}
              r={isSelected ? 7 : 5}
              fill="#d6d9e2"
              stroke={isSelected ? '#61dafb' : '#8892a0'}
              strokeWidth={isSelected ? 3 : 1.5}
              onPointerDown={(event) => startDrag(event, 'mid_point', index, point.x, point.y)}
            />
          );
        })}

        {track.cones.map((cone, index) => {
          const screen = worldToScreen(cone, width, height, viewport);
          const radius = Math.max(6, coneRadius(cone.size) * viewport.scale);
          const isSelected = selectedIds.includes(`cone:${index}`);
          return (
            <g key={`cone-${index}`} onPointerDown={(event) => startDrag(event, 'cone', index, cone.x, cone.y)}>
              <circle
                cx={screen.x}
                cy={screen.y}
                r={radius}
                fill={coneColorToFill(cone.color)}
                stroke={isSelected ? '#ffffff' : '#1d2335'}
                strokeWidth={isSelected ? 3 : 1.5}
              />
              {showConeLabels && (
                <text x={screen.x} y={screen.y - radius - 8} textAnchor="middle" className="canvas-label">
                  {cone.name}
                </text>
              )}
            </g>
          );
        })}

        {selectionRect && selectedPoints.length > 0 && !selectionBox && (
          <>
            <rect
              x={Math.min(selectionRect.topLeft.x, selectionRect.bottomRight.x)}
              y={Math.min(selectionRect.topLeft.y, selectionRect.bottomRight.y)}
              width={Math.abs(selectionRect.bottomRight.x - selectionRect.topLeft.x)}
              height={Math.abs(selectionRect.bottomRight.y - selectionRect.topLeft.y)}
              className="selection-outline"
            />
            <line
              x1={selectionRect.rotateOrigin.x}
              y1={selectionRect.topLeft.y}
              x2={rotateHandle?.x ?? selectionRect.rotateOrigin.x}
              y2={rotateHandle?.y ?? selectionRect.topLeft.y}
              className="rotate-guide"
            />
            <circle
              cx={rotateHandle?.x ?? selectionRect.rotateOrigin.x}
              cy={rotateHandle?.y ?? selectionRect.topLeft.y}
              r={7}
              className="rotate-handle"
              onPointerDown={startRotate}
            />
          </>
        )}

        {selectionBox && (
          <rect
            x={Math.min(selectionBox.start.x, selectionBox.current.x)}
            y={Math.min(selectionBox.start.y, selectionBox.current.y)}
            width={Math.abs(selectionBox.current.x - selectionBox.start.x)}
            height={Math.abs(selectionBox.current.y - selectionBox.start.y)}
            className="selection-box"
          />
        )}
      </svg>
    </section>
  );
}
