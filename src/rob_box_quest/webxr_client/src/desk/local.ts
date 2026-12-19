import { LOCAL_COSTMAP_MAX_AGE_MS, LOCAL_PATH_MAX_AGE_MS } from "../nav/nav_layer";
import { parseLocalCostmap, parseLocalPath, COST_UNKNOWN } from "../nav/local_nav_payload";
import { mapToBaseLink, baseLinkToMap, type Pose2D, type Xy } from "../nav/nav_frames";
import type { projectGrid } from "./controls";

// Local data may be in odom, while the floor plan is in map. Only compose
// them when a recent robot pose in the matching local frame is available.
export function createLocalLayer() {
  let pose: { frame: string; value: Pose2D; time: number } | null = null;
  let path: { frame: string; points: Xy[]; time: number } | null = null;
  let grid: { frame: string; origin: Xy; resolution: number; time: number } | null = null;
  const buffer = document.createElement("canvas");
  return {
    ingestLocalPath(data: Uint8Array) {
      const decoded = parseLocalPath(data);
      if (!decoded) return false;
      const { robot, frame, points } = decoded;
      const time = performance.now();
      if (robot) pose = { frame, value: robot, time };
      path = { frame, points, time };
      return true;
    },
    ingestLocalCostmap(data: Uint8Array) {
      const decoded = parseLocalCostmap(data);
      if (!decoded) return false;
      const { robot, frame, width, height, cells, originX, originY, resolution } = decoded;
      const time = performance.now();
      if (robot) pose = { frame, value: robot, time };
      grid = { frame, origin: { x: originX, y: originY }, resolution, time };
      buffer.width = width;
      buffer.height = height;
      const ctx = buffer.getContext("2d")!;
      const colors = ctx.createImageData(width, height);
      cells.forEach((value, i) => {
        if (value === COST_UNKNOWN || value === 0) return;
        colors.data.set([255, 118, 75, Math.round(1.7 * Math.min(value, 100))], i * 4);
      });
      ctx.putImageData(colors, 0, 0);
      return true;
    },
    draw(ctx: CanvasRenderingContext2D, robot: Pose2D, view: ReturnType<typeof projectGrid>) {
      const now = performance.now();
      if (!pose || now - pose.time > LOCAL_COSTMAP_MAX_AGE_MS) return;
      const local = pose.value;
      function project(point: Xy) {
        const world = baseLinkToMap(robot, mapToBaseLink(local, point));
        return view.xy(world.x, world.y);
      }
      ctx.save();
      if (grid && grid.frame === pose.frame && now - grid.time <= LOCAL_COSTMAP_MAX_AGE_MS) {
        ctx.save();
        ctx.translate(...project(grid.origin));
        ctx.rotate(local.yaw - robot.yaw);
        const scale = view.pixels * grid.resolution;
        ctx.scale(scale, -scale);
        ctx.drawImage(buffer, 0, 0);
        ctx.restore();
      }
      if (path && path.frame === pose.frame && now - path.time <= LOCAL_PATH_MAX_AGE_MS) {
        ctx.strokeStyle = "#ffcc66";
        ctx.lineWidth = 3;
        ctx.beginPath();
        for (const pt of path.points) ctx.lineTo(...project(pt));
        ctx.stroke();
      }
      ctx.restore();
    },
    clear() { pose = path = grid = null; }
  };
}
