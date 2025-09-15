
import { Frame, Point3D } from './frame';

const CAMERA_Y_PER_X: number = 0.5;
const PIXELS_PER_METER: number = 10;

export function setFillColor(ctx: CanvasRenderingContext2D, color: string | CanvasGradient): void {
    ctx.fillStyle = color;
}


// The 3D frame defines x as down the hill, z as up to the sky, and y as across the hill.
export function getXYScreen(point: Point3D): [number, number] {
    return [
        point.y * PIXELS_PER_METER,
        -point.z * PIXELS_PER_METER + point.x * CAMERA_Y_PER_X * PIXELS_PER_METER
    ];
}

interface PathPoint {
    x: number;
    y: number;
}

function clipPath(path: PathPoint[], xmin: number, xmax: number): PathPoint[] {
    let clippedPath = clipAgainstBoundary(path, xmin, 'xmin');
    clippedPath = clipAgainstBoundary(clippedPath, xmax, 'xmax');
    return clippedPath;
}

function clipAgainstBoundary(path: PathPoint[], boundary: number, side: 'xmin' | 'xmax'): PathPoint[] {
    // Implementation would need to be added
    return path;
}


let CAMERA_UNIT_VECTOR: Point3D = {x: -1, y:0, z: -CAMERA_Y_PER_X};
const len: number = Math.sqrt(CAMERA_UNIT_VECTOR.x * CAMERA_UNIT_VECTOR.x + CAMERA_UNIT_VECTOR.y * CAMERA_UNIT_VECTOR.y + CAMERA_UNIT_VECTOR.z * CAMERA_UNIT_VECTOR.z);
CAMERA_UNIT_VECTOR.x /= len;
CAMERA_UNIT_VECTOR.y /= len;
CAMERA_UNIT_VECTOR.z /= len;

function getSortDepth(point: Point3D): number {
    return point.x + point.z * CAMERA_Y_PER_X;
}


interface PointWithFrame extends Point3D {
    frame?: Frame;
}

// Primitive line segment, defined by two points in a given frame
class LineSegment {
    points: PointWithFrame[];
    frame: Frame;
    color: string;
    thickness: number;
    worldPoints: Point3D[] = [];
    sortDepth: number = 0;

    constructor(points: PointWithFrame[], frame: Frame, color: string, thickness: number) {
        this.points = points; // Array of points in the local frame of this segment
        this.frame = frame; // Reference frame for the segment
        this.color = color;
        this.thickness = thickness;
        this.calculate();
    }

    calculate(): void {
        this.worldPoints = [];
        for (const point of this.points) {
            if (point.frame) {
                this.worldPoints.push(point.frame.toWorld(point));
            } else {
                this.worldPoints.push(this.frame.toWorld(point));
            }
        }

        this.sortDepth = getSortDepth(
            {
                x: (this.worldPoints[0].x + this.worldPoints[1].x) / 2, 
                y: (this.worldPoints[0].y + this.worldPoints[1].y) / 2,
                z: (this.worldPoints[0].z + this.worldPoints[1].z) / 2
            }
        );
    }

    setFrame(frame: Frame): void {
        this.frame = frame;
        this.calculate();
    }

    // Returns points in the world frame
    inWorldFrame(): Point3D[] {
        return this.worldPoints;
    }

    averageX(): number {
        return (this.worldPoints[0].x + this.worldPoints[1].x) / 2;
    }

    averageY(): number {
        return (this.worldPoints[0].y + this.worldPoints[1].y) / 2;
    } 

    averageZ(): number {
        return (this.worldPoints[0].z + this.worldPoints[1].z) / 2;
    }



    draw(ctx: CanvasRenderingContext2D): void {
        ctx.miterLimit = 1;
        ctx.strokeStyle = this.color;
        ctx.lineWidth = this.thickness * PIXELS_PER_METER;
        ctx.beginPath();
        
        const [firstX, firstY] = getXYScreen(this.worldPoints[0]);
        ctx.moveTo(firstX, firstY);
        
        for (let i = 1; i < this.worldPoints.length; i++) {
            const [x, y] = getXYScreen(this.worldPoints[i]);
            ctx.lineTo(x, y);
        }
        
        ctx.stroke();
    }
}

export class Ball {
    position: Point3D;
    radius: number;
    frame: Frame;
    color: string;
    worldPosition: Point3D = { x: 0, y: 0, z: 0 };
    sortDepth: number = 0;

    constructor(position: Point3D, radius: number, frame: Frame, color: string) {
        this.position = position;
        this.radius = radius;
        this.frame = frame;
        this.color = color;
        this.calculate();
    }

    calculate(): void {
        this.worldPosition = this.frame.toWorld(this.position);
        this.sortDepth = getSortDepth(this.worldPosition);
    }

    inWorldFrame(): Point3D[] {
        return [this.worldPosition, this.worldPosition];
    }

    setFrame(frame: Frame): void {
        this.frame = frame;
        this.calculate();
    }

    averageX(): number {
        return this.worldPosition.x;
    }

    averageY(): number {
        return this.worldPosition.y;
    }

    averageZ(): number {
        return this.worldPosition.z;
    }

    draw(ctx: CanvasRenderingContext2D): void {
        const [x, y] = getXYScreen(this.worldPosition);
        setFillColor(ctx, this.color);
        ctx.beginPath();
        ctx.arc(x, y, this.radius * PIXELS_PER_METER, 0, 2 * Math.PI);
        ctx.fill();
    }

}

class Hemisphere {
    radius: number;
    liftRadius: number;
    frame: Frame;
    color: string;
    baseColor: string;
    positionInWorldFrame: Point3D = { x: 0, y: 0, z: 0 };
    topPoint: Point3D = { x: 0, y: 0, z: 0 };
    sortDepth: number = 0;

    constructor(radius: number, liftRadius: number, frame: Frame, color: string, baseColor: string) {
        this.radius = radius;
        this.liftRadius = liftRadius;
        this.frame = frame;
        this.color = color;
        this.baseColor = baseColor;
        this.calculate();
    }

    calculate(): void {
        this.positionInWorldFrame = this.frame.toWorld({x: 0, y: 0, z: 0});

        this.topPoint = this.frame.toWorld({x: 0, y: 0, z: 1.0});
        this.sortDepth = (getSortDepth(this.positionInWorldFrame) + getSortDepth(this.topPoint)) / 2;
    }

    averageX(): number {
        return this.positionInWorldFrame.x;
    }

    averageY(): number {
        return this.positionInWorldFrame.y;
    }

    averageZ(): number {
        return this.positionInWorldFrame.z;
    }

    drawBase(ctx: CanvasRenderingContext2D, squash: number, color: string): void {
        setFillColor(ctx, color);
        ctx.save(); {
            ctx.scale(squash, 1);
            ctx.beginPath();
            ctx.arc(0, 0, this.radius * PIXELS_PER_METER, 0, 2 * Math.PI);
            ctx.fill();
        } ctx.restore();
    }

    drawLift(ctx: CanvasRenderingContext2D, squash: number, color: string): void {
        setFillColor(ctx, color);
        ctx.save(); {
            ctx.scale(squash, 1);
            ctx.beginPath();
            ctx.arc(0, 0, this.radius * PIXELS_PER_METER, 3 * Math.PI / 2, Math.PI / 2, );
            ctx.fill();
        } ctx.restore();
    }

    draw(ctx: CanvasRenderingContext2D): void {
        const center = getXYScreen(this.positionInWorldFrame);
        const topUnit = getXYScreen(this.topPoint);
        const unitVector3D = {x: this.topPoint.x - this.positionInWorldFrame.x, y: this.topPoint.y - this.positionInWorldFrame.y, z: this.topPoint.z - this.positionInWorldFrame.z};
        
        const crossProduct = {
            x: unitVector3D.y * CAMERA_UNIT_VECTOR.z - unitVector3D.z * CAMERA_UNIT_VECTOR.y, 
            y: unitVector3D.z * CAMERA_UNIT_VECTOR.x - unitVector3D.x * CAMERA_UNIT_VECTOR.z, 
            z: unitVector3D.x * CAMERA_UNIT_VECTOR.y - unitVector3D.y * CAMERA_UNIT_VECTOR.x};

        //const unitInPixels = getXYScreen(unitVector3D);
        //const angleFromVertical = Math.atan2(unitInPixels[1], unitInPixels[0]) + Math.PI / 2;
        
        const newVectorEndpoint = {x: this.positionInWorldFrame.x + crossProduct.x, y: this.positionInWorldFrame.y + crossProduct.y, z: this.positionInWorldFrame.z + crossProduct.z};
        const EndPointInPixels = getXYScreen(newVectorEndpoint);
        const vectorAtExtreme = {x: EndPointInPixels[0] - center[0], y: EndPointInPixels[1] - center[1]};
        const vectorToTop = {x: topUnit[0] - center[0], y: topUnit[1] - center[1]};

        const angleFromVertical = Math.atan2(vectorAtExtreme.y, vectorAtExtreme.x) + Math.PI / 2;
        let squash = 1 - Math.sqrt(vectorToTop.x * vectorToTop.x + vectorToTop.y * vectorToTop.y) / PIXELS_PER_METER;

        ctx.save(); {
            ctx.translate(center[0], center[1]);
            ctx.rotate(angleFromVertical);
            if (getSortDepth(this.positionInWorldFrame) > getSortDepth(this.topPoint)) {
                this.drawLift(ctx, this.liftRadius / this.radius, this.color);
                this.drawBase(ctx, squash, this.baseColor);
            } else {
                this.drawLift(ctx, this.liftRadius / this.radius, this.color);
                this.drawBase(ctx, squash, this.color);
            }

        } ctx.restore();
    }
}

interface DynamicColor {
    dynamic: boolean;
    value: string;
    name: string;
}

interface StrokeConfig {
    color: string;
    thickness: number;
}

interface BodySegmentPoint {
    position: Point3D;
    radius: number;
    color?: string;
    use_for_sort?: boolean;
    skip?: boolean;
    frame?: Frame;
}

interface ScreenPoint {
    x: number;
    y: number;
}

interface Renderable {
    sortDepth: number;
    calculate(): void;
    draw(ctx: CanvasRenderingContext2D): void;
    setFrame?(frame: Frame): void;
    update_callbacks?: { [key: string]: (value: any) => void };
}

export class Circle {
    position: Point3D;
    radius: number;
    frame: Frame;
    stroke: StrokeConfig | null;
    update_callbacks: { [key: string]: (value: any) => void };
    color: string;
    positionInWorldFrame: Point3D;
    quadCorners: Point3D[];
    quadCornerPoints: Point3D[];
    screenPoints: {x: number, y: number}[];
    midpoints: {x: number, y: number}[];
    tangents: {x: number, y: number}[];
    bezierPoints: {x: number, y: number}[];
    sortDepth: number = 0;

    constructor(position: Point3D, radius: number, frame: Frame, color: string | DynamicColor, stroke: StrokeConfig | null = null) {
        this.position = position;
        this.radius = radius;
        this.frame = frame;
        this.stroke = stroke;
        this.update_callbacks = {};
        if (typeof color === 'object' && color.dynamic) {
            this.color = color.value;
            this.update_callbacks[color.name] = (color: string) => {
                this.color = color;
            };
        } else {
            this.color = color as string;
        }
        this.positionInWorldFrame = {x: 0, y: 0, z: 0};
        this.quadCorners = [
            {x: 0, y: 0, z: 0},
            {x: 0, y: 0, z: 0},
            {x: 0, y: 0, z: 0},
            {x: 0, y: 0, z: 0}
        ];
        // Pre-calculate the corner points since position and radius are constant
        this.quadCornerPoints = [
            {x: position.x - radius, y: position.y - radius, z: position.z},
            {x: position.x + radius, y: position.y - radius, z: position.z},
            {x: position.x + radius, y: position.y + radius, z: position.z},
            {x: position.x - radius, y: position.y + radius, z: position.z}
        ];
        
        // Pre-allocate objects for draw method to avoid allocations
        this.screenPoints = [
            {x: 0, y: 0},
            {x: 0, y: 0},
            {x: 0, y: 0},
            {x: 0, y: 0}
        ];
        this.midpoints = [
            {x: 0, y: 0},
            {x: 0, y: 0},
            {x: 0, y: 0},
            {x: 0, y: 0}
        ];
        this.tangents = [
            {x: 0, y: 0},
            {x: 0, y: 0},
            {x: 0, y: 0},
            {x: 0, y: 0}
        ];
        this.bezierPoints = [
            {x: 0, y: 0},
            {x: 0, y: 0},
            {x: 0, y: 0},
            {x: 0, y: 0}
        ];
        
        this.calculate();

    }

    calculate(): void {
        this.positionInWorldFrame = this.frame.toWorld(this.position, null, this.positionInWorldFrame);
        this.sortDepth = getSortDepth(this.positionInWorldFrame);
        
        // Transform the pre-calculated corner points to world coordinates
        this.quadCorners[0] = this.frame.toWorld(this.quadCornerPoints[0], null, this.quadCorners[0]);
        this.quadCorners[1] = this.frame.toWorld(this.quadCornerPoints[1], null, this.quadCorners[1]);
        this.quadCorners[2] = this.frame.toWorld(this.quadCornerPoints[2], null, this.quadCorners[2]);
        this.quadCorners[3] = this.frame.toWorld(this.quadCornerPoints[3], null, this.quadCorners[3]);
    }

    setFrame(frame: Frame): void {
        this.frame = frame;
        this.calculate();
    }

    inWorldFrame(): Point3D[] {
        return this.quadCorners;
    }

    draw(ctx: CanvasRenderingContext2D): void {
        const k = 0.5522847;
        setFillColor(ctx, this.color);
        
        // Convert quad corners to screen coordinates using pre-allocated objects
        for (let i = 0; i < 4; i++) {
            const [x, y] = getXYScreen(this.quadCorners[i]);
            this.screenPoints[i].x = x;
            this.screenPoints[i].y = y;
        }

        // Calculate midpoints and tangents using pre-allocated objects
        for (let i = 0; i < 4; i++) {
            const p1 = this.screenPoints[i];
            const p2 = this.screenPoints[(i + 1) % 4];

            const mx = (p1.x + p2.x) / 2;
            const my = (p1.y + p2.y) / 2;
            this.midpoints[i].x = mx;
            this.midpoints[i].y = my;

            const dx = p2.x - p1.x;
            const dy = p2.y - p1.y;
            const len = Math.hypot(dx, dy);
            this.tangents[i].x = (dx / len) * len * k / 2;
            this.tangents[i].y = (dy / len) * len * k / 2;
        }

        ctx.beginPath();
        for (let i = 0; i < 4; i++) {
            const p0 = this.midpoints[i];
            this.bezierPoints[0].x = p0.x + this.tangents[i].x;
            this.bezierPoints[0].y = p0.y + this.tangents[i].y;
            
            const p3 = this.midpoints[(i + 1) % 4];
            this.bezierPoints[1].x = p3.x - this.tangents[(i + 1) % 4].x;
            this.bezierPoints[1].y = p3.y - this.tangents[(i + 1) % 4].y;

            if (i === 0) ctx.moveTo(p0.x, p0.y);
            ctx.bezierCurveTo(
                this.bezierPoints[0].x, this.bezierPoints[0].y,
                this.bezierPoints[1].x, this.bezierPoints[1].y,
                p3.x, p3.y
            );
        }
        ctx.closePath();
        ctx.fill();
        
        // Draw stroke if specified
        if (this.stroke) {
            ctx.strokeStyle = this.stroke.color;
            ctx.lineWidth = this.stroke.thickness;
            ctx.stroke();
        }
    }
}

export class CylinderProjection {
    topRadiusX: number;
    topRadiusY: number;
    bottomRadiusX: number;
    bottomRadiusY: number;
    height: number;
    points: PathPoint[];
    frame: Frame;
    color: string;
    positionInWorldFrame: Point3D = { x: 0, y: 0, z: 0 };
    topPoint: Point3D = { x: 0, y: 0, z: 0 };
    worldPoints: Point3D[][] = [];
    sortDepth: number = 0;

    constructor(topRadiusX: number, topRadiusY: number, bottomRadiusX: number, bottomRadiusY: number, height: number, points: PathPoint[], frame: Frame, color: string) {
        this.topRadiusX = topRadiusX;
        this.topRadiusY = topRadiusY;
        this.bottomRadiusX = bottomRadiusX;
        this.bottomRadiusY = bottomRadiusY;
        this.height = height;
        this.frame = frame;
        this.color = color;
        this.points = points;
        this.calculate();
    }

    clipPoints(angleOfTerminus: number): PathPoint[][] {
        // Normalize angle to [0, 2π]
        angleOfTerminus = angleOfTerminus % (2 * Math.PI);
        if (angleOfTerminus < 0) {
            angleOfTerminus += 2 * Math.PI;
        }

        // Calculate end angle
        let endAngle = angleOfTerminus + Math.PI;
        
        // Filter points based on angle range
        let shapes: PathPoint[][] = [];
        
        if (endAngle <= 2 * Math.PI) {
            // Simple case - no wrap around
            shapes.push( clipPath(this.points, angleOfTerminus, endAngle));
        } else {
            // Wrap around case - need to keep points connected
            shapes.push(clipPath(this.points, angleOfTerminus, 2 * Math.PI));
            shapes.push(clipPath(this.points, 0, endAngle % (2 * Math.PI)));
        }
        return shapes;
    }

    cylinderProjection(points: PathPoint[]): Point3D[] {
        return points.map(point => {
            const theta = point.x;
            const radiusX = this.topRadiusX + (this.bottomRadiusX - this.topRadiusX) * (1 - point.y);
            const radiusY = this.topRadiusY + (this.bottomRadiusY - this.topRadiusY) * (1 - point.y);
            const x = -radiusX * Math.cos(theta);
            const y = -radiusY * Math.sin(theta); 
            const z = point.y * this.height;
            return {x, y, z};
        });
    }

    calculate(): void {
        this.positionInWorldFrame = this.frame.toWorld({x: 0, y: 0, z: 0});
        this.sortDepth = getSortDepth(this.positionInWorldFrame);
        this.worldPoints = [];
        const center = getXYScreen(this.positionInWorldFrame);
        this.topPoint = this.frame.toWorld({x: 0, y: 0, z: 1.0});
        const topUnit = getXYScreen(this.topPoint);
        const unitVector3D = {x: this.topPoint.x - this.positionInWorldFrame.x, y: this.topPoint.y - this.positionInWorldFrame.y, z: this.topPoint.z - this.positionInWorldFrame.z};
        const crossProduct = {
            x: unitVector3D.y * CAMERA_UNIT_VECTOR.z - unitVector3D.z * CAMERA_UNIT_VECTOR.y, 
            y: unitVector3D.z * CAMERA_UNIT_VECTOR.x - unitVector3D.x * CAMERA_UNIT_VECTOR.z, 
            z: unitVector3D.x * CAMERA_UNIT_VECTOR.y - unitVector3D.y * CAMERA_UNIT_VECTOR.x};
        const newVectorEndpoint = {x: this.positionInWorldFrame.x + crossProduct.x, y: this.positionInWorldFrame.y + crossProduct.y, z: this.positionInWorldFrame.z + crossProduct.z};
        const EndPointInPixels = getXYScreen(newVectorEndpoint);
        const vectorAtExtreme = {x: EndPointInPixels[0] - center[0], y: EndPointInPixels[1] - center[1]};
        const angleToLargeRadius = Math.atan2(vectorAtExtreme.y, vectorAtExtreme.x) + Math.PI / 2;
        const seamPoint = this.frame.toWorld({x: -1, y: 0, z: 0});
        const seamPointInPixels = getXYScreen(seamPoint);
        const angleToSeam = Math.atan2(seamPointInPixels[1] - center[1], seamPointInPixels[0] - center[0]);
        let angleOfTerminus = -(angleToLargeRadius - angleToSeam) + Math.PI / 2;
        
        
        let clippedPoints = this.clipPoints(angleOfTerminus);

        for (const shape of clippedPoints) {
            const cylinderProjectionPoints = this.cylinderProjection(shape);
            this.worldPoints.push(cylinderProjectionPoints.map(point => this.frame.toWorld(point)));
            this.sortDepth = this.worldPoints.map(points => 
                points.length > 0 ? points.map(point => getSortDepth(point)).reduce((a, b) => Math.max(a, b)) : -Infinity
            ).reduce((a, b) => Math.max(a, b));
        }
    }

    draw(ctx: CanvasRenderingContext2D): void {
        ctx.fillStyle = this.color;
        for (const worldPoints of this.worldPoints) {
            const points2D = worldPoints.map(point => getXYScreen(point));
            ctx.beginPath();
            if (points2D.length > 0) {
                ctx.moveTo(points2D[0][0], points2D[0][1]);
                for (const point of points2D) {
                    const [x, y] = point;
                    ctx.lineTo(x, y); 
                }
                ctx.closePath();
            }
        }
        ctx.fill();
    }
}

export class Polygon {
    points: Point3D[];
    frame: Frame;
    color: string;
    pointsInWorldFrame: Point3D[] = [];
    sortDepth: number = 0;

    constructor(points: Point3D[], frame: Frame, color: string) {
        this.points = points;
        this.frame = frame;
        this.color = color;
        this.calculate();
    }

    calculate(): void {
        this.pointsInWorldFrame = this.points.map(point => this.frame.toWorld(point));
        this.sortDepth = getSortDepth(
            {x: this.averageX(), y: this.averageY(), z: this.averageZ()}
        );
    }

    setFrame(frame: Frame): void {
        this.frame = frame;
        this.calculate();
    }

    averageX(): number {
        return this.pointsInWorldFrame.map(point => point.x).reduce((a, b) => a + b, 0) / this.points.length;
    }   

    averageY(): number {
        return this.pointsInWorldFrame.map(point => point.y).reduce((a, b) => a + b, 0) / this.points.length;
    }

    averageZ(): number {
        return this.pointsInWorldFrame.map(point => point.z).reduce((a, b) => a + b, 0) / this.points.length;
    }

    draw(ctx: CanvasRenderingContext2D): void {
        setFillColor(ctx, this.color);
        ctx.beginPath();
        this.pointsInWorldFrame.forEach(point => {
            const [x, y] = getXYScreen(point);
            ctx.lineTo(x, y);
        });
        ctx.fill();
    }
}

export class BodySegment {
    frame: Frame;
    points: Point3D[];
    first_point: BodySegmentPoint;
    second_point: BodySegmentPoint;
    points_for_sort: number[];
    color: string;
    worldPoints: Point3D[] = [];
    sortDepth: number = 0;

    constructor(first_point: BodySegmentPoint, second_point: BodySegmentPoint, frame: Frame, color: string) {
        this.frame = frame;
        this.points = [first_point.position, second_point.position];
        this.first_point = first_point;
        this.second_point = second_point;
        this.points_for_sort = [];
        if (first_point.use_for_sort) {
            this.points_for_sort.push(0);
        } else if (second_point.use_for_sort) {
            this.points_for_sort.push(1);
        } else {
            this.points_for_sort.push(0);
            this.points_for_sort.push(1);
        }
        this.color = color;
        this.calculate();
    }

    calculate(): void {
        this.worldPoints = this.points.map(point => this.frame.toWorld(point));
        if (this.points_for_sort.length == 1) {
            this.sortDepth = getSortDepth(this.worldPoints[this.points_for_sort[0]]);
        } else {
            this.sortDepth = getSortDepth(
                {x: this.averageX(), y: this.averageY(), z: this.averageZ()}
            );
        }
        
    }

    setFrame(frame: Frame): void {
        this.frame = frame;      
        this.calculate();
    }

    averageX(): number {
        return (this.worldPoints[0].x + this.worldPoints[1].x) / 2;
    }

    averageY(): number {
        return (this.worldPoints[0].y + this.worldPoints[1].y) / 2;
    }

    averageZ(): number {
        return (this.worldPoints[0].z + this.worldPoints[1].z) / 2;
    }

    draw(ctx: CanvasRenderingContext2D): void {
        const [x1, y1] = getXYScreen(this.worldPoints[0]);
        const [x2, y2] = getXYScreen(this.worldPoints[1]);
        
        const r1 = this.first_point.radius * PIXELS_PER_METER;
        const r2 = this.second_point.radius * PIXELS_PER_METER;
        
        // Calculate the direction vector
        const dx = x2 - x1;
        const dy = y2 - y1;
        
        // Calculate the length (norm) of the direction vector
        const norm = Math.sqrt(dx * dx + dy * dy);
        
        // Calculate the unit perpendicular vector
        const perpX = dy / norm;
        const perpY = -dx / norm;
        
        if (this.first_point.color || this.second_point.color) {
            const gradient = ctx.createLinearGradient(x1, y1, x2, y2);
            gradient.addColorStop(0, this.first_point.color || this.color);
            gradient.addColorStop(1, this.second_point.color || this.color);
            setFillColor(ctx, gradient);
        } else {
            setFillColor(ctx, this.color);
        }

        
        // Draw the first circle
        
        ctx.beginPath();
        if (this.first_point.skip !== true) {
            ctx.moveTo(x1, y1);
            ctx.arc(x1, y1, r1, 0, 2 * Math.PI);
        }
        
        // Draw the trapezoid
        ctx.moveTo(x1 + r1 * perpX, y1 + r1 * perpY);
        ctx.lineTo(x2 + r2 * perpX, y2 + r2 * perpY);
        ctx.lineTo(x2 - r2 * perpX, y2 - r2 * perpY);
        ctx.lineTo(x1 - r1 * perpX, y1 - r1 * perpY);

        
        // Draw the second circle
        if (this.second_point.skip !== true) { 
            ctx.moveTo(x2, y2);
            ctx.arc(x2, y2, r2, 0, 2 * Math.PI);
        }
        
        ctx.fill();
    }

}

export class KinematicRenderer {
    num_layers: number;
    components: Renderable[][];
    frames: Frame[];
    dynamicFrames: Frame[];
    baseFrames: Frame[];

    constructor(num_layers: number = 1) {
        this.num_layers = num_layers;
        this.components = [];
        for (let i = 0; i < num_layers; i++) {
            this.components.push([]);
        }
        this.frames = [];
        this.dynamicFrames = [];
        this.baseFrames = [];
    }

    update(dt: number, data: { [key: string]: any }): void {
        this.reset();
        for (let frame of this.dynamicFrames) {
            if (frame.name && data[frame.name] && frame.update_callback) {
                frame.update_callback(data[frame.name]);
            }
        }
        for (let layer of this.components) {
            for (let component of layer) {
                if (component.update_callbacks) {
                    for (let name in component.update_callbacks) {
                        if (data[name]) {
                            component.update_callbacks[name](data[name]);
                        }
                    }
                }
            }
        }
        this.calculate();
    }

    calculate(): void {
        for (let layer of this.components) {
            for (let component of layer) {
                component.calculate();
            }
        }
    }

    reset(): void {
        for (let frame of this.frames) {
            frame.reset();
        }
    }

    frame(): Frame {
        const f =  new Frame();
        this.baseFrames.push(f);
        return f;
    }

    attachToFrame(frame: Frame): void {
        for (let baseFrame of this.baseFrames) {
            baseFrame.parent = frame;
        }
        for (let frame of this.frames) {
            frame.deepReset();
        }
    }

    addFrame(frame: Frame): void {
        if (!this.frames.includes(frame)) {
            this.frames.push(frame);
        }
        if (frame.dynamic && !this.dynamicFrames.includes(frame)) {
            this.dynamicFrames.push(frame);
        }
        if (frame.parent) {
            this.addFrame(frame.parent);
        }
    }

    bodySegment(first_point: BodySegmentPoint, second_point: BodySegmentPoint, frame: Frame, color: string, layer: number): BodySegment {
        this.addFrame(frame);
        const segment = new BodySegment(first_point, second_point, frame, color);
        this.addComponent(segment, layer);
        return segment;
    }

    lineSegment(points: PointWithFrame[], frame: Frame, color: string, thickness: number, layer: number): LineSegment {
        this.addFrame(frame);
        const segment = new LineSegment(points, frame, color, thickness);
        this.addComponent(segment, layer);
        return segment;
    }

    ball(position: Point3D, radius: number, frame: Frame, color: string, layer: number): Ball {
        this.addFrame(frame);
        const ball = new Ball(position, radius, frame, color);
        this.addComponent(ball, layer);
        return ball;
    }

    polygon(points: Point3D[], frame: Frame, color: string, layer: number): Polygon {
        this.addFrame(frame);
        const polygon = new Polygon(points, frame, color);
        this.addComponent(polygon, layer);
        return polygon;
    }

    circle(position: Point3D, radius: number, frame: Frame, color: string | DynamicColor, layer: number, stroke: StrokeConfig | null = null): Circle {
        this.addFrame(frame);
        const circle = new Circle(position, radius, frame, color, stroke);
        this.addComponent(circle, layer);
        return circle;
    }

    hemisphere(radius: number, liftRadius: number, frame: Frame, color: string, baseColor: string, layer: number): Hemisphere {
        this.addFrame(frame);
        const hemisphere = new Hemisphere(radius, liftRadius, frame, color, baseColor);
        this.addComponent(hemisphere, layer);
        return hemisphere;
    }

    cylinderProjection(topRadiusX: number, topRadiusY: number, bottomRadiusX: number, bottomRadiusY: number, height: number, points: PathPoint[], frame: Frame, color: string, layer: number): CylinderProjection {
        this.addFrame(frame);
        const cylinderProjection = new CylinderProjection(topRadiusX, topRadiusY, bottomRadiusX, bottomRadiusY, height, points, frame, color);
        this.addComponent(cylinderProjection, layer);
        return cylinderProjection;
    }
    
    private _mirroredAbout(component: Renderable, layer: number, transformPoint: (point: Point3D) => Point3D): Renderable {
        if (component instanceof Polygon) {
            // It is a polygon
            const mirrored = new Polygon(component.points.map(transformPoint), component.frame, component.color);
            this.addComponent(mirrored, layer);
            return mirrored;
        } else if (component instanceof BodySegment) {
            // It is a body segment
            const first_point = {
                position: transformPoint(component.first_point.position), 
                radius: component.first_point.radius, 
                color: component.first_point.color,
                frame: component.first_point.frame
            };
            const second_point = {
                position: transformPoint(component.second_point.position),
                radius: component.second_point.radius,
                color: component.second_point.color,
                frame: component.second_point.frame
            };
            const mirrored = new BodySegment(first_point, second_point, component.frame, component.color);
            this.addComponent(mirrored, layer);
            return mirrored;
        } else if (component instanceof LineSegment) {
            // It is a line segment
            const mirrored = new LineSegment(component.points.map(transformPoint), component.frame, component.color, component.thickness);
            this.addComponent(mirrored, layer);
            return mirrored;
        } else if (component instanceof Circle) {
            // It is a circle
            const mirrored = new Circle(transformPoint(component.position), component.radius, component.frame, component.color, component.stroke);
            this.addComponent(mirrored, layer);
            return mirrored;
        } else {
            throw new Error(`Mirroring not implemented for this component type: ${component.constructor.name}`);
        }
    }

    addMirroredAboutX(component: Renderable, layer: number): Renderable {
        return this._mirroredAbout(component, layer, point => ({
            x: -point.x,
            y: point.y, 
            z: point.z
        }));
    }

    addMirroredAboutY(component: Renderable, layer: number): Renderable {
        return this._mirroredAbout(component, layer, point => ({
            x: point.x,
            y: -point.y,
            z: point.z
        }));
    }

    addMirroredAboutZ(component: Renderable, layer: number): Renderable {
        return this._mirroredAbout(component, layer, point => ({
            x: point.x,
            y: point.y,
            z: -point.z
        }));
    }

    addComponent(component: Renderable, layer: number): void {
        this.components[layer].push(component);
    }

    draw(ctx: CanvasRenderingContext2D): void {
        for (let layer = 0; layer < this.num_layers; layer++) {
            let sortedByX = this.components[layer].sort((a, b) => a.sortDepth - b.sortDepth);
            for (let component of sortedByX) {
                component.draw(ctx);
            }
        }
    }
}