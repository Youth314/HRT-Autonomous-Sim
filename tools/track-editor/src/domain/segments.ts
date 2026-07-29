import type { PathPoint, PathSegment, SegmentType, TrackData, TrackPath } from '../types/track';

export const ARC_SAMPLE_COUNT = 32;
export const BEZIER_SAMPLE_COUNT = 32;

const CIRCUMCIRCLE_EPSILON = 1e-9;
const TWO_PI = Math.PI * 2;

export interface SegmentPointCountRule {
  min: number;
  max?: number;
}

export interface SegmentPointCountValidation {
  valid: boolean;
  actual: number;
  expected: string;
  message?: string;
}

export interface SegmentEndpoints {
  startPointId?: string;
  endPointId?: string;
}

export type SegmentRenderIssueCode =
  | 'missing-segment'
  | 'unsupported-segment-type'
  | 'invalid-point-count'
  | 'missing-point'
  | 'invalid-point'
  | 'arc-collinear';

export interface SegmentRenderIssue {
  code: SegmentRenderIssueCode;
  message: string;
  segmentId: string;
  pointId?: string;
  pointIds?: string[];
}

export interface SegmentRenderSource {
  segmentId: string;
  type: SegmentType | string;
  pointIds: string[];
  startPointId?: string;
  endPointId?: string;
  sourcePoints: PathPoint[];
  sampledPoints: PathPoint[];
  pathData: string;
  warnings: SegmentRenderIssue[];
  errors: SegmentRenderIssue[];
}

interface SegmentGeometryOutput {
  sampledPoints: PathPoint[];
  pathData: string;
  warnings: SegmentRenderIssue[];
}

interface SegmentGeometryInput {
  segmentId: string;
  points: PathPoint[];
}

type SegmentGeometryBuilder = (input: SegmentGeometryInput) => SegmentGeometryOutput;

export interface SegmentDefinition {
  type: SegmentType;
  label: string;
  pointCount: SegmentPointCountRule;
  buildGeometry: SegmentGeometryBuilder;
}

export const SUPPORTED_SEGMENT_TYPES: readonly SegmentType[] = ['line', 'arc', 'bezier'];

export const SEGMENT_REGISTRY = {
  line: {
    type: 'line',
    label: 'Line',
    pointCount: { min: 2, max: 2 },
    buildGeometry: buildLineGeometry,
  },
  arc: {
    type: 'arc',
    label: 'Arc',
    pointCount: { min: 3, max: 3 },
    buildGeometry: buildArcGeometry,
  },
  bezier: {
    type: 'bezier',
    label: 'Bezier',
    pointCount: { min: 2 },
    buildGeometry: buildBezierGeometry,
  },
} satisfies Record<SegmentType, SegmentDefinition>;

export function isSupportedSegmentType(type: unknown): type is SegmentType {
  return typeof type === 'string' && (SUPPORTED_SEGMENT_TYPES as readonly string[]).includes(type);
}

export function getSegmentDefinition(type: unknown): SegmentDefinition | undefined {
  return isSupportedSegmentType(type) ? SEGMENT_REGISTRY[type] : undefined;
}

export function validateSegmentPointCount(type: unknown, pointCount: number): SegmentPointCountValidation {
  const definition = getSegmentDefinition(type);
  if (!definition) {
    return {
      valid: false,
      actual: pointCount,
      expected: 'supported segment type',
      message: `Unsupported segment type: ${String(type)}.`,
    };
  }

  const { min, max } = definition.pointCount;
  const valid = pointCount >= min && (max === undefined || pointCount <= max);
  const expected = max === undefined || min !== max ? `${min}+ points` : `${min} points`;

  return {
    valid,
    actual: pointCount,
    expected,
    message: valid ? undefined : `${definition.label} segment expects ${expected}; received ${pointCount}.`,
  };
}

export function getSegmentEndpoints(segment: Pick<PathSegment, 'point_ids'> | { point_ids?: readonly string[] }): SegmentEndpoints {
  const pointIds = Array.isArray(segment.point_ids) ? segment.point_ids : [];
  return {
    startPointId: pointIds[0],
    endPointId: pointIds[pointIds.length - 1],
  };
}

export function buildSegmentRenderSource(track: TrackData, segmentId: string): SegmentRenderSource {
  const segment = track.path.segments[segmentId];
  if (!segment) {
    return createErrorSource(segmentId, 'missing', [], [
      {
        code: 'missing-segment',
        message: `Segment not found: ${segmentId}.`,
        segmentId,
      },
    ]);
  }

  const pointIds = Array.isArray(segment.point_ids) ? [...segment.point_ids] : [];
  const { startPointId, endPointId } = getSegmentEndpoints({ point_ids: pointIds });
  const definition = getSegmentDefinition(segment.type);

  if (!definition) {
    return createErrorSource(segmentId, String(segment.type), pointIds, [
      {
        code: 'unsupported-segment-type',
        message: `Unsupported segment type: ${String(segment.type)}.`,
        segmentId,
        pointIds,
      },
    ]);
  }

  const pointCount = validateSegmentPointCount(definition.type, pointIds.length);
  if (!pointCount.valid) {
    return createErrorSource(segmentId, definition.type, pointIds, [
      {
        code: 'invalid-point-count',
        message: pointCount.message ?? `Invalid point count for ${definition.type} segment.`,
        segmentId,
        pointIds,
      },
    ]);
  }

  const { points, errors } = resolveSegmentPoints(track, segmentId, pointIds);
  if (errors.length > 0) {
    return createErrorSource(segmentId, definition.type, pointIds, errors);
  }

  const geometry = definition.buildGeometry({ segmentId, points });

  return {
    segmentId,
    type: definition.type,
    pointIds,
    startPointId,
    endPointId,
    sourcePoints: points.map(copyPoint),
    sampledPoints: geometry.sampledPoints,
    pathData: geometry.pathData,
    warnings: geometry.warnings,
    errors: [],
  };
}

export function buildPathRenderSources(track: TrackData): SegmentRenderSource[] {
  return track.path.order.map((segmentId) => buildSegmentRenderSource(track, segmentId));
}

export interface PathHandleLink {
  controlId: string;
  junctionId: string;
  segmentId: string;
}

export interface PathPointClassification {
  /** 仅作为 bezier 段中间控制点使用的 point id（画布默认隐藏，选中相关对象时显示） */
  controlPointIds: Set<string>;
  /** 控制柄连线：bezier 首/末中间控制点各连向所在端的接头 */
  handleLinks: PathHandleLink[];
  /** 接头 id → 关联控制柄 id（拖拽接头时联动平移） */
  junctionHandles: Map<string, string[]>;
  /** 控制柄 id → 所属 segment id（选中段时显示其控制柄） */
  controlOwners: Map<string, string[]>;
}

/**
 * 按结构推断 path point 的角色：只出现在 bezier 段中间位置（非任何段首尾）的点
 * 是控制柄，其余（段端点、未被引用的点）按普通穿越点对待。
 * arc 的中点在曲线上，不算控制柄。
 */
export function classifyPathPoints(path: TrackPath): PathPointClassification {
  const endpointIds = new Set<string>();
  Object.values(path.segments).forEach((segment) => {
    const pointIds = Array.isArray(segment.point_ids) ? segment.point_ids : [];
    if (pointIds.length > 0) {
      endpointIds.add(pointIds[0]);
      endpointIds.add(pointIds[pointIds.length - 1]);
    }
  });

  const controlPointIds = new Set<string>();
  const handleLinks: PathHandleLink[] = [];
  const junctionHandles = new Map<string, string[]>();
  const controlOwners = new Map<string, string[]>();

  const addLink = (controlId: string, junctionId: string, segmentId: string) => {
    handleLinks.push({ controlId, junctionId, segmentId });
    junctionHandles.set(junctionId, [...(junctionHandles.get(junctionId) ?? []), controlId]);
  };

  Object.entries(path.segments).forEach(([segmentId, segment]) => {
    if (segment.type !== 'bezier' || !Array.isArray(segment.point_ids) || segment.point_ids.length < 3) {
      return;
    }
    const pointIds = segment.point_ids;
    const interior = pointIds.slice(1, -1).filter((pointId) => !endpointIds.has(pointId));
    interior.forEach((controlId) => {
      controlPointIds.add(controlId);
      controlOwners.set(controlId, [...(controlOwners.get(controlId) ?? []), segmentId]);
    });

    const first = interior[0];
    const last = interior[interior.length - 1];
    if (first) {
      addLink(first, pointIds[0], segmentId);
    }
    if (last) {
      // 二次 bezier 只有一个中间点时，同一控制柄连向两端
      addLink(last, pointIds[pointIds.length - 1], segmentId);
    }
  });

  return { controlPointIds, handleLinks, junctionHandles, controlOwners };
}

function buildLineGeometry({ points }: SegmentGeometryInput): SegmentGeometryOutput {
  const sampledPoints = [copyPoint(points[0]), copyPoint(points[1])];
  return {
    sampledPoints,
    pathData: buildPathData(sampledPoints),
    warnings: [],
  };
}

function buildArcGeometry({ segmentId, points }: SegmentGeometryInput): SegmentGeometryOutput {
  const [start, mid, end] = points;
  const circle = getCircumcircle(start, mid, end);

  if (!circle) {
    const sampledPoints = [copyPoint(start), copyPoint(end)];
    return {
      sampledPoints,
      pathData: buildPathData(sampledPoints),
      warnings: [
        {
          code: 'arc-collinear',
          message: 'Arc points are collinear; rendered as a line fallback.',
          segmentId,
        },
      ],
    };
  }

  const startAngle = Math.atan2(start.y - circle.y, start.x - circle.x);
  const midAngle = Math.atan2(mid.y - circle.y, mid.x - circle.x);
  const endAngle = Math.atan2(end.y - circle.y, end.x - circle.x);
  const ccwSweep = positiveDelta(startAngle, endAngle);
  const midOnCcwSweep = positiveDelta(startAngle, midAngle) <= ccwSweep + CIRCUMCIRCLE_EPSILON;
  const sweep = midOnCcwSweep ? ccwSweep : -(TWO_PI - ccwSweep);
  const sampledPoints = sampleRange(ARC_SAMPLE_COUNT, (t) => {
    const angle = startAngle + sweep * t;
    return withOptionalZ(
      {
        x: circle.x + Math.cos(angle) * circle.radius,
        y: circle.y + Math.sin(angle) * circle.radius,
      },
      interpolateZ(points, t),
    );
  });

  return {
    sampledPoints,
    pathData: buildPathData(sampledPoints),
    warnings: [],
  };
}

function buildBezierGeometry({ points }: SegmentGeometryInput): SegmentGeometryOutput {
  const sampledPoints = sampleRange(BEZIER_SAMPLE_COUNT, (t) => deCasteljau(points, t));
  return {
    sampledPoints,
    pathData: buildPathData(sampledPoints),
    warnings: [],
  };
}

function resolveSegmentPoints(track: TrackData, segmentId: string, pointIds: string[]): { points: PathPoint[]; errors: SegmentRenderIssue[] } {
  const points: PathPoint[] = [];
  const errors: SegmentRenderIssue[] = [];

  pointIds.forEach((pointId) => {
    const point = track.path.points[pointId];
    if (!point) {
      errors.push({
        code: 'missing-point',
        message: `Segment ${segmentId} references missing point: ${pointId}.`,
        segmentId,
        pointId,
        pointIds,
      });
      return;
    }

    if (!isFinitePoint(point)) {
      errors.push({
        code: 'invalid-point',
        message: `Segment ${segmentId} references non-finite point: ${pointId}.`,
        segmentId,
        pointId,
        pointIds,
      });
      return;
    }

    points.push(point);
  });

  return { points, errors };
}

function createErrorSource(segmentId: string, type: string, pointIds: string[], errors: SegmentRenderIssue[]): SegmentRenderSource {
  const { startPointId, endPointId } = getSegmentEndpoints({ point_ids: pointIds });
  return {
    segmentId,
    type,
    pointIds,
    startPointId,
    endPointId,
    sourcePoints: [],
    sampledPoints: [],
    pathData: '',
    warnings: [],
    errors,
  };
}

function getCircumcircle(a: PathPoint, b: PathPoint, c: PathPoint): { x: number; y: number; radius: number } | undefined {
  const d = 2 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
  if (Math.abs(d) < CIRCUMCIRCLE_EPSILON) {
    return undefined;
  }

  const aSquared = a.x * a.x + a.y * a.y;
  const bSquared = b.x * b.x + b.y * b.y;
  const cSquared = c.x * c.x + c.y * c.y;
  const x = (aSquared * (b.y - c.y) + bSquared * (c.y - a.y) + cSquared * (a.y - b.y)) / d;
  const y = (aSquared * (c.x - b.x) + bSquared * (a.x - c.x) + cSquared * (b.x - a.x)) / d;

  return {
    x,
    y,
    radius: Math.hypot(a.x - x, a.y - y),
  };
}

function deCasteljau(points: PathPoint[], t: number): PathPoint {
  const includeZ = points.every((point) => Number.isFinite(point.z));
  let working = points.map((point) => ({
    x: point.x,
    y: point.y,
    z: includeZ ? point.z ?? 0 : undefined,
  }));

  while (working.length > 1) {
    working = working.slice(0, -1).map((point, index) => ({
      x: lerp(point.x, working[index + 1].x, t),
      y: lerp(point.y, working[index + 1].y, t),
      z: includeZ ? lerp(point.z ?? 0, working[index + 1].z ?? 0, t) : undefined,
    }));
  }

  return withOptionalZ({ x: working[0].x, y: working[0].y }, working[0].z);
}

function sampleRange(count: number, sample: (t: number) => PathPoint): PathPoint[] {
  if (count <= 1) {
    return [sample(0)];
  }

  return Array.from({ length: count }, (_, index) => sample(index / (count - 1)));
}

function buildPathData(points: PathPoint[]): string {
  if (points.length === 0) {
    return '';
  }

  const [start, ...rest] = points;
  return [`M ${formatNumber(start.x)} ${formatNumber(start.y)}`, ...rest.map((point) => `L ${formatNumber(point.x)} ${formatNumber(point.y)}`)].join(' ');
}

function positiveDelta(from: number, to: number): number {
  return normalizeAngle(to - from);
}

function normalizeAngle(angle: number): number {
  const normalized = angle % TWO_PI;
  return normalized < 0 ? normalized + TWO_PI : normalized;
}

function interpolateZ(points: PathPoint[], t: number): number | undefined {
  const [start, , end] = points;
  if (!Number.isFinite(start.z) || !Number.isFinite(end.z)) {
    return undefined;
  }
  return lerp(start.z ?? 0, end.z ?? 0, t);
}

function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

function copyPoint(point: PathPoint): PathPoint {
  return point.z === undefined ? { x: point.x, y: point.y } : { x: point.x, y: point.y, z: point.z };
}

function withOptionalZ(point: Pick<PathPoint, 'x' | 'y'>, z: number | undefined): PathPoint {
  return z === undefined ? { x: point.x, y: point.y } : { x: point.x, y: point.y, z };
}

function isFinitePoint(point: PathPoint): boolean {
  return Number.isFinite(point.x) && Number.isFinite(point.y) && (point.z === undefined || Number.isFinite(point.z));
}

function formatNumber(value: number): string {
  const rounded = Math.round(value * 1_000_000) / 1_000_000;
  return String(Object.is(rounded, -0) ? 0 : rounded);
}
