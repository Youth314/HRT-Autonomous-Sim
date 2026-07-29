import type { PathPoint, TrackPath } from '../types/track';

/**
 * 绘制中线时的穿越点：曲线严格经过的位置。
 * 点序即行驶方向，与生成的 path.order 一致。
 */
export interface ThroughPoint {
  x: number;
  y: number;
  /** 为 true 时，本点到下一个穿越点之间存为精确 line 段（绘制时 Shift 落点） */
  lineToNext?: boolean;
}

interface Vec2 {
  x: number;
  y: number;
}

const EPSILON = 1e-9;

function sub(a: Vec2, b: Vec2): Vec2 {
  return { x: a.x - b.x, y: a.y - b.y };
}

function add(a: Vec2, b: Vec2): Vec2 {
  return { x: a.x + b.x, y: a.y + b.y };
}

function scale(v: Vec2, s: number): Vec2 {
  return { x: v.x * s, y: v.y * s };
}

function magnitude(v: Vec2): number {
  return Math.hypot(v.x, v.y);
}

/** 保持幅值不变，把切线转到给定方向（方向零向量时原样返回）。 */
function alignDirection(tangent: Vec2, direction: Vec2): Vec2 {
  const directionLength = magnitude(direction);
  if (directionLength < EPSILON) {
    return tangent;
  }
  return scale(direction, magnitude(tangent) / directionLength);
}

/**
 * 均匀 Catmull-Rom 切线（张力 0.5）：
 * 内部点 m_i = (P_{i+1} − P_{i−1}) / 2，开环端点取单侧差分，闭环按模回绕。
 * 与直线跨相邻的接头把切线方向对齐直线方向（幅值沿用 CR 结果），保证 G1。
 */
function computeTangents(points: ThroughPoint[], closed: boolean): Vec2[] {
  const n = points.length;
  const tangents: Vec2[] = [];

  for (let i = 0; i < n; i += 1) {
    if (closed) {
      tangents.push(scale(sub(points[(i + 1) % n], points[(i - 1 + n) % n]), 0.5));
    } else if (i === 0) {
      tangents.push(sub(points[1], points[0]));
    } else if (i === n - 1) {
      tangents.push(sub(points[n - 1], points[n - 2]));
    } else {
      tangents.push(scale(sub(points[i + 1], points[i - 1]), 0.5));
    }
  }

  for (let i = 0; i < n; i += 1) {
    const prevIndex = i === 0 ? (closed ? n - 1 : -1) : i - 1;
    const prevIsLine = prevIndex >= 0 && Boolean(points[prevIndex].lineToNext);
    const hasNextSpan = closed || i < n - 1;
    const nextIsLine = hasNextSpan && Boolean(points[i].lineToNext);

    if (prevIsLine && nextIsLine) {
      continue; // 两侧都是直线跨：接头无曲线控制柄，折角由直线自身决定
    }
    if (prevIsLine) {
      tangents[i] = alignDirection(tangents[i], sub(points[i], points[prevIndex]));
    } else if (nextIsLine) {
      const nextIndex = closed ? (i + 1) % n : i + 1;
      tangents[i] = alignDirection(tangents[i], sub(points[nextIndex], points[i]));
    }
  }

  return tangents;
}

/**
 * 由穿越点序列生成 path（Catmull-Rom 闭式转三次 bezier 链）。
 *
 * - 每一跨曲线为一段 cubic bezier：[P_i, P_i + m_i/3, P_{i+1} − m_{i+1}/3, P_{i+1}]，
 *   相邻段共享穿越点 id，接头切线连续（G1）由构造保证；
 * - `lineToNext` 的跨存为精确 line 段，两侧接头切线已对齐直线方向；
 * - closed 为 true 时末段终点复用首点 id（闭环结构性推导，不写 closed 字段）。
 */
/**
 * 从现有 path 抽取穿越点序列（"重新平滑"的逆向入口）。
 *
 * 注意这不是无损逆变换：只取各段共享端点（接头）的位置与 line 跨标记，
 * 手调过的 bezier 控制柄信息会被丢弃——重建后曲线回到纯 Catmull-Rom 形态。
 * path 含 arc 段时拒绝（arc 中点在曲线上，转 bezier 会改变几何）。
 */
export function extractThroughPoints(path: TrackPath): { points: ThroughPoint[]; closed: boolean } {
  if (!Array.isArray(path.order) || path.order.length === 0) {
    throw new Error('path.order 为空，无法重新平滑。');
  }

  const segments = path.order.map((segmentId) => {
    const segment = path.segments[segmentId];
    if (!segment) {
      throw new Error(`segment 不存在：${segmentId}。`);
    }
    if (segment.type === 'arc') {
      throw new Error('path 含 arc 段，暂不支持重新平滑（arc 转 bezier 会改变几何）。');
    }
    return segment;
  });

  const junctionIds: string[] = [segments[0].point_ids[0]];
  segments.forEach((segment, index) => {
    if (segment.point_ids[0] !== junctionIds[index]) {
      throw new Error('path 段间不连通，请先修复连通性再重新平滑。');
    }
    junctionIds.push(segment.point_ids[segment.point_ids.length - 1]);
  });

  const closed = junctionIds.length > 2 && junctionIds[junctionIds.length - 1] === junctionIds[0];
  if (closed) {
    junctionIds.pop();
  }

  const points = junctionIds.map((pointId, index) => {
    const point = path.points[pointId];
    if (!point) {
      throw new Error(`path point 不存在：${pointId}。`);
    }
    const through: ThroughPoint = { x: point.x, y: point.y };
    if (segments[index]?.type === 'line') {
      through.lineToNext = true;
    }
    return through;
  });

  return { points, closed };
}

export function buildPathFromThroughPoints(throughPoints: ThroughPoint[], closed: boolean): TrackPath {
  const n = throughPoints.length;
  if (closed ? n < 3 : n < 2) {
    throw new Error(closed ? '闭环至少需要 3 个穿越点。' : '开环至少需要 2 个穿越点。');
  }

  const tangents = computeTangents(throughPoints, closed);
  const junctionId = (index: number) => `wp_${String(index + 1).padStart(3, '0')}`;

  const points: Record<string, PathPoint> = {};
  const segments: TrackPath['segments'] = {};
  const order: string[] = [];

  throughPoints.forEach((point, index) => {
    points[junctionId(index)] = { x: point.x, y: point.y };
  });

  const spanCount = closed ? n : n - 1;
  for (let i = 0; i < spanCount; i += 1) {
    const nextIndex = (i + 1) % n;
    const segmentId = `seg_${String(i + 1).padStart(3, '0')}`;
    const startId = junctionId(i);
    const endId = junctionId(nextIndex);

    if (throughPoints[i].lineToNext) {
      segments[segmentId] = { type: 'line', point_ids: [startId, endId] };
    } else {
      const c1 = add(throughPoints[i], scale(tangents[i], 1 / 3));
      const c2 = sub(throughPoints[nextIndex], scale(tangents[nextIndex], 1 / 3));
      const c1Id = `${segmentId}_c1`;
      const c2Id = `${segmentId}_c2`;
      points[c1Id] = { x: c1.x, y: c1.y };
      points[c2Id] = { x: c2.x, y: c2.y };
      segments[segmentId] = { type: 'bezier', point_ids: [startId, c1Id, c2Id, endId] };
    }
    order.push(segmentId);
  }

  return { points, segments, order };
}
