
export interface Point3D {
    x: number;
    y: number;
    z: number;
}

export interface Vector3D {
    x: number;
    y: number;
    z: number;
}

export const Vector3D = {
    dotProduct(v1: Vector3D, v2: Vector3D): number {
        return v1.x * v2.x + v1.y * v2.y + v1.z * v2.z;
    },
}

type Matrix3x3 = [[number, number, number], [number, number, number], [number, number, number]];

interface Transform {
    rotationMatrix: Matrix3x3;
    translation: Point3D;
}

interface CachedTransformTo {
    frame: Frame | null;
    transform: Transform;
}

type UpdateCallback = (value: any) => void;

const IDENTITY_MATRIX: Matrix3x3 = [
    [1, 0, 0],
    [0, 1, 0], 
    [0, 0, 1]
];

export const Matrix = {
  
    transpose(m: Matrix3x3, out: Matrix3x3 | null = null): Matrix3x3 {
        if (!out) {
            out = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
        }
        out[0][0] = m[0][0];
        out[0][1] = m[1][0];
        out[0][2] = m[2][0];
        out[1][0] = m[0][1];
        out[1][1] = m[1][1];
        out[1][2] = m[2][1];
        out[2][0] = m[0][2];
        out[2][1] = m[1][2];
        out[2][2] = m[2][2];
        return out;
    },

    // Matrix multiplication helper function
        matrixMultiply(A: Matrix3x3, B: Matrix3x3, out: Matrix3x3 | null = null): Matrix3x3 {
        const result: Matrix3x3 = out || [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
        // Row 0
        result[0][0] = A[0][0] * B[0][0] + A[0][1] * B[1][0] + A[0][2] * B[2][0];
        result[0][1] = A[0][0] * B[0][1] + A[0][1] * B[1][1] + A[0][2] * B[2][1];
        result[0][2] = A[0][0] * B[0][2] + A[0][1] * B[1][2] + A[0][2] * B[2][2];

        // Row 1 
        result[1][0] = A[1][0] * B[0][0] + A[1][1] * B[1][0] + A[1][2] * B[2][0];
        result[1][1] = A[1][0] * B[0][1] + A[1][1] * B[1][1] + A[1][2] * B[2][1];
        result[1][2] = A[1][0] * B[0][2] + A[1][1] * B[1][2] + A[1][2] * B[2][2];

        // Row 2
        result[2][0] = A[2][0] * B[0][0] + A[2][1] * B[1][0] + A[2][2] * B[2][0];
        result[2][1] = A[2][0] * B[0][1] + A[2][1] * B[1][1] + A[2][2] * B[2][1];
        result[2][2] = A[2][0] * B[0][2] + A[2][1] * B[1][2] + A[2][2] * B[2][2];

        return result;
    },

    quaternion(m: Matrix3x3, out: {x: number, y: number, z: number, w: number} | null = null) : {x: number, y: number, z: number, w: number} {
        if (!out) {
            out = {x: 0, y: 0, z: 0, w: 0};
        }
        const trace = m[0][0] + m[1][1] + m[2][2];
        if (trace > 1e-6) {
            out.w = 0.5 * Math.sqrt(trace + 1);
            out.x = (m[2][1] - m[1][2]) / (4 * out.w);
            out.y = (m[0][2] - m[2][0]) / (4 * out.w);
            out.z = (m[1][0] - m[0][1]) / (4 * out.w);
        } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
            out.x = 0.5 * Math.sqrt(m[0][0] - m[1][1] - m[2][2] + 1);
            out.y = (m[1][0] + m[0][1]) / (4 * out.x);
            out.z = (m[2][0] + m[0][2]) / (4 * out.x);
            out.w = (m[2][1] - m[1][2]) / (4 * out.x);
        } else if (m[1][1] > m[2][2]) {
            out.y = 0.5 * Math.sqrt(m[1][1] - m[0][0] - m[2][2] + 1);
            out.x = (m[1][0] + m[0][1]) / (4 * out.y);
            out.z = (m[2][1] + m[1][2]) / (4 * out.y);
            out.w = (m[0][2] - m[2][0]) / (4 * out.y);
        } else {
            out.z = 0.5 *Math.sqrt(m[2][2] - m[0][0] - m[1][1] + 1);
            out.x = (m[2][0] + m[0][2]) / (4 * out.z);
            out.y = (m[1][2] + m[2][1]) / (4 * out.z);
            out.w = (m[1][0] - m[0][1]) / (4 * out.z);
        }
        if (out.w < 0) {
            out.x = -out.x;
            out.y = -out.y;
            out.z = -out.z;
            out.w = -out.w;
        }
        return Quaternion.normalize(out, out); // in place normalization
    }
};

export const Quaternion = {
    multiply(q1: {x: number, y: number, z: number, w: number}, q2: {x: number, y: number, z: number, w: number}, out: {x: number, y: number, z: number, w: number} | null = null): {x: number, y: number, z: number, w: number} {
        if (!out) {
            out = {x: 0, y: 0, z: 0, w: 0};
        }
        out.w = q1.w * q2.w - q1.x * q2.x - q1.y * q2.y - q1.z * q2.z;
        out.x = q1.w * q2.x + q1.x * q2.w + q1.y * q2.z - q1.z * q2.y;
        out.y = q1.w * q2.y + q1.y * q2.w + q1.z * q2.x - q1.x * q2.z;
        out.z = q1.w * q2.z + q1.z * q2.w + q1.x * q2.y - q1.y * q2.x;
        return out;
    },

    inverse(q: {x: number, y: number, z: number, w: number}, out: {x: number, y: number, z: number, w: number} | null = null): {x: number, y: number, z: number, w: number} {
        if (!out) {
            out = {x: 0, y: 0, z: 0, w: 0};
        }
        out.x = -q.x;
        out.y = -q.y;
        out.z = -q.z;
        out.w = q.w;
        return out;
    },

    normalize(q: {x: number, y: number, z: number, w: number}, out: {x: number, y: number, z: number, w: number} | null = null): {x: number, y: number, z: number, w: number} {
        if (!out) {
            out = {x: 0, y: 0, z: 0, w: 0};
        }
        const norm = Math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        out.x = q.x / norm;
        out.y = q.y / norm;
        out.z = q.z / norm;
        out.w = q.w / norm;
        return out;
    },

    difference(target: {x: number, y: number, z: number, w: number}, current: {x: number, y: number, z: number, w: number}, out: {x: number, y: number, z: number, w: number} | null = null): {x: number, y: number, z: number, w: number} {
        if (!out) {
            out = {x: 0, y: 0, z: 0, w: 0};
        }
        out = Quaternion.multiply(target, Quaternion.inverse(current), out);
        if (out.w < 0) {
            out.x = -out.x;
            out.y = -out.y;
            out.z = -out.z;
            out.w = -out.w;
        }
        return Quaternion.normalize(out, out);
    }
}

export class KinematicChain {
    numJoints: number;
    jointFrames: Frame[];
    tip: Frame;

    constructor(tip: Frame) {
        this.numJoints = 0;
        this.jointFrames = [];
        this.tip = tip;
        let lastFrame = tip;
        while(true) {
            if (lastFrame.parent === null) {
                break;
            }
            lastFrame = lastFrame.parent;
            if (lastFrame.dynamic) {
                this.jointFrames.push(lastFrame);
            }
        }
        this.jointFrames.reverse();
        this.numJoints = this.jointFrames.length;
    }

    setJointAngles(angles: number[]): void {
        for (let i = 0; i < this.numJoints; i++) {
            if (this.jointFrames[i].update_callback) {
                this.jointFrames[i].update_callback!(angles[i]);
            }
        }
        this.reset();
    }

    getJointAngles(): number[] {
        const angles = new Array(this.numJoints);
        for (let i = 0; i < this.numJoints; i++) {
            angles[i] = this.jointFrames[i].jointAngle;
        }
        return angles;
    }

    getTipPosition(jointAngles: number[] | null = null): Point3D {
        const currentJointAngles = this.getJointAngles();
        if (jointAngles) {       
            this.setJointAngles(jointAngles);
        }
        const position = this.tip.toWorld({x: 0, y: 0, z: 0});
        if (jointAngles) {
            this.setJointAngles(currentJointAngles);
        }
        return position;
    }

    reset(): void {
        this.tip.reset();
        for (const frame of this.jointFrames) {
            frame.reset();
        }
    }

    deepReset(): void {
        this.tip.deepReset();
        for (const frame of this.jointFrames) {
            frame.deepReset();
        }
    }
}

export enum FrameType {
    PRISMATIC,
    REVOLUTE,
    STATIC
}

export class Frame {
    parent: Frame | null;
    translation: Point3D;
    rotationMatrix: Matrix3x3;
    name: string | null;
    staticCachedTransformTo: CachedTransformTo | null;
    dynamicCachedTransformTo: Transform | null;
    dynamicPreAllocatedRotationMatrix: Matrix3x3;
    preAllocatedRotatedTranslation1: Point3D;
    preAllocatedRotatedTranslation2: Point3D;
    transformScratchObjects: { [key: string]: Transform };
    dynamic: boolean;
    update_callback: UpdateCallback | null;
    type: FrameType = FrameType.STATIC;
    jointUnitVector: Point3D = { x: 0, y: 0, z: 0 };
    jointAngle: number = 0;

    constructor(parent: Frame | null = null) {
        this.parent = parent;
        this.translation = { x: 0, y: 0, z: 0 };
        // Store single 3x3 rotation matrix, initialized as identity matrix
        this.rotationMatrix = IDENTITY_MATRIX;
        this.name = null;
        this.staticCachedTransformTo = null;
        this.dynamicCachedTransformTo = null;
        this.dynamicPreAllocatedRotationMatrix = [[0,0,0], [0,0,0], [0,0,0]];
        // Pre-allocated objects to avoid allocations in getTransformTo
        this.preAllocatedRotatedTranslation1 = { x: 0, y: 0, z: 0 };
        this.preAllocatedRotatedTranslation2 = { x: 0, y: 0, z: 0 };
        // Pre-allocated transform objects for different target frames
        this.transformScratchObjects = {};
        this.dynamic = false;
        this.update_callback = null;
        this.jointAngle = 0;
    }

    static fromTransform(transform: Transform, parent: Frame | null = null): Frame {
        const frame = new Frame();
        frame.rotationMatrix = transform.rotationMatrix;
        frame.translation = transform.translation;
        return frame;
    }

    reset(): void {
        this.dynamicCachedTransformTo = null;
    }

    deepReset(): void {
        this.staticCachedTransformTo = null;
        if (this.parent) {
            this.parent.deepReset();
        }
    }

    getTransformScratch(targetFrame: Frame | string | null): Transform {
        const key = targetFrame === null ? 'null' : (typeof targetFrame === 'string' ? targetFrame : targetFrame.name || 'object');
        if (!this.transformScratchObjects[key]) {
            this.transformScratchObjects[key] = {
                rotationMatrix: [[0,0,0], [0,0,0], [0,0,0]],
                translation: { x: 0, y: 0, z: 0 }
            };
        }
        return this.transformScratchObjects[key];
    }

    calculateStaticCachedTransformTo(): void {
        // First find the next dynamic parent
        let nextDynamicParent = this.parent;
        while (nextDynamicParent !== null && !nextDynamicParent.dynamic) {
            nextDynamicParent = nextDynamicParent.parent;
        }
        
        // Calculate transform from this frame to the next dynamic parent
        const transform = this.parent ? this.getTransformTo(nextDynamicParent, this.getTransformScratch(nextDynamicParent)) : {
            rotationMatrix: IDENTITY_MATRIX,
            translation: {x: 0, y: 0, z: 0}
        };

        this.staticCachedTransformTo = {
            frame: nextDynamicParent,
            transform: transform
        };
    }

    getRotationAboutX(rad: number, out: Matrix3x3 | null = null): Matrix3x3 {
        const cos = Math.cos(rad);
        const sin = Math.sin(rad);
        if (out) {
            out[0][0] = 1;
            out[0][1] = 0;
            out[0][2] = 0;
            out[1][0] = 0;
            out[1][1] = cos;
            out[1][2] = -sin;
            out[2][0] = 0;
            out[2][1] = sin;
            out[2][2] = cos;
            return out;
        }
        return [
            [1, 0, 0],
            [0, cos, -sin],
            [0, sin, cos]
        ];
    }

    getRotationAboutY(rad: number, out: Matrix3x3 | null = null): Matrix3x3 {
        const cos = Math.cos(rad);
        const sin = Math.sin(rad);
        if (out) {
            out[0][0] = cos;
            out[0][1] = 0;
            out[0][2] = sin;
            out[1][0] = 0;
            out[1][1] = 1;
            out[1][2] = 0;
            out[2][0] = -sin;
            out[2][1] = 0;
            out[2][2] = cos;
            return out;
        }
        return [
            [cos, 0, sin],
            [0, 1, 0],
            [-sin, 0, cos]
        ];
    }

    getRotationAboutZ(rad: number, out: Matrix3x3 | null = null): Matrix3x3 {
        const cos = Math.cos(rad);
        const sin = Math.sin(rad);
        if (out) {
            out[0][0] = cos;
            out[0][1] = -sin;
            out[0][2] = 0;
            out[1][0] = sin;
            out[1][1] = cos;    
            out[1][2] = 0;
            out[2][0] = 0;
            out[2][1] = 0;
            out[2][2] = 1;
            return out;
        }
        return [
            [cos, -sin, 0],
            [sin, cos, 0],
            [0, 0, 1]
        ];
    }

    // Rotate about X-axis by a specified radians
    rotate_about_x(rad: number, name: string | null = null, dynamic: boolean = false): Frame {
        const newFrame = new Frame(this);
        newFrame.rotationMatrix = this.getRotationAboutX(rad);
        newFrame.name = name;
        newFrame.dynamic = dynamic;
        newFrame.calculateStaticCachedTransformTo();
        if (dynamic) {
            const scratchRotationMatrix: Matrix3x3 = [[0,0,0], [0,0,0], [0,0,0]];
            newFrame.update_callback = (rad: number) => {
                newFrame.rotationMatrix = this.getRotationAboutX(rad, scratchRotationMatrix);
                newFrame.jointAngle = rad;
            }
            newFrame.type = FrameType.REVOLUTE;
            newFrame.jointUnitVector = { x: 1, y: 0, z: 0 };
        }
        return newFrame;
    }

    // Rotate about Y-axis by a specified radians 
    rotate_about_y(rad: number, name: string | null = null, dynamic: boolean = false): Frame {
        const newFrame = new Frame(this);
        newFrame.rotationMatrix = this.getRotationAboutY(rad);
        newFrame.name = name;
        newFrame.dynamic = dynamic;
        newFrame.calculateStaticCachedTransformTo();
        if (dynamic) {
            const scratchRotationMatrix: Matrix3x3 = [[0,0,0], [0,0,0], [0,0,0]];
            newFrame.update_callback = (rad: number) => {
                newFrame.rotationMatrix = this.getRotationAboutY(rad, scratchRotationMatrix);
                newFrame.jointAngle = rad;
            }
            newFrame.type = FrameType.REVOLUTE;
            newFrame.jointUnitVector = { x: 0, y: 1, z: 0 };
        }
        return newFrame;
    }

    rotate_about_z(rad: number, name: string | null = null, dynamic: boolean = false): Frame {
        const newFrame = new Frame(this);
        newFrame.rotationMatrix = this.getRotationAboutZ(rad);
        newFrame.name = name;
        newFrame.dynamic = dynamic;
        newFrame.calculateStaticCachedTransformTo();
        if (dynamic) {
            newFrame.update_callback = (rad: number) => {
                newFrame.rotationMatrix = this.getRotationAboutZ(rad);
                newFrame.jointAngle = rad;
            }
            newFrame.type = FrameType.REVOLUTE;
            newFrame.jointUnitVector = { x: 0, y: 0, z: 1 };
        }
        return newFrame;
    }

    // Translate in 3D space by specified x, y, z
    static_translate(x: number, y: number, z: number): Frame {
        const newFrame = new Frame(this);
        newFrame.translation = { x, y, z };
        newFrame.calculateStaticCachedTransformTo();
        newFrame.type = FrameType.STATIC;
        return newFrame;
    }

    translate_x(x: number, name:string) : Frame {
        const newFrame = new Frame(this);
        newFrame.translation = { x, y: 0, z: 0 };
        newFrame.name = name;
        newFrame.dynamic = true;
        newFrame.type = FrameType.PRISMATIC;
        newFrame.jointUnitVector = { x: 1, y: 0, z: 0 };
        newFrame.update_callback = (x: number) => {
            newFrame.translation = { x, y: 0, z: 0 };
            newFrame.jointAngle = x;
        }
        return newFrame;
    }

    translate_y(y: number, name:string) : Frame {
        const newFrame = new Frame(this);
        newFrame.translation = { x: 0, y, z: 0 };
        newFrame.name = name;
        newFrame.dynamic = true;
        newFrame.type = FrameType.PRISMATIC;
        newFrame.jointUnitVector = { x: 0, y: 1, z: 0 };
        newFrame.update_callback = (y: number) => {
            newFrame.translation = { x: 0, y, z: 0 };
            newFrame.jointAngle = y;
        }
        return newFrame;
    }

    translate_z(z: number, name:string) : Frame {
        const newFrame = new Frame(this);
        newFrame.translation = { x: 0, y: 0, z };
        newFrame.name = name;
        newFrame.dynamic = true;
        newFrame.type = FrameType.PRISMATIC;
        newFrame.jointUnitVector = { x: 0, y: 0, z: 1 };
        newFrame.update_callback = (z: number) => {
            newFrame.translation = { x: 0, y: 0, z };
            newFrame.jointAngle = z;
        }
        return newFrame;
    }

    // Applies a rotation matrix to a point
    static applyRotationMatrix(point: Point3D, rotationMatrix: Matrix3x3, out: Point3D | null = null): Point3D {
        const { x, y, z } = point;
        if (out) {
            out.x = rotationMatrix[0][0] * x + rotationMatrix[0][1] * y + rotationMatrix[0][2] * z;
            out.y = rotationMatrix[1][0] * x + rotationMatrix[1][1] * y + rotationMatrix[1][2] * z;
            out.z = rotationMatrix[2][0] * x + rotationMatrix[2][1] * y + rotationMatrix[2][2] * z;
            return out;
        }
        return {
            x: rotationMatrix[0][0] * x + rotationMatrix[0][1] * y + rotationMatrix[0][2] * z,
            y: rotationMatrix[1][0] * x + rotationMatrix[1][1] * y + rotationMatrix[1][2] * z,
            z: rotationMatrix[2][0] * x + rotationMatrix[2][1] * y + rotationMatrix[2][2] * z
        };
    }

    // Recursive method to get the composite transformation to the target frame
    // Target frame can be null, which means the world frame, a string, which is
    // a frame name, or a Frame object
    getTransformTo(targetFrame: Frame | string | null = null, out: Transform | null = null): Transform {
        if (targetFrame !== null) {
            //debugger;
        }
        // First check dynamic cache for transform to world
        if (targetFrame === null && this.dynamicCachedTransformTo) {
            return this.dynamicCachedTransformTo;
        }

        // For static transforms, check if we have cached transform to next dynamic parent
        if (targetFrame === null && this.staticCachedTransformTo && !this.dynamic) {
            const nextDynamicFrame = this.staticCachedTransformTo.frame;

            // If no dynamic parent, return cached transform
            if (nextDynamicFrame === null) {
                return this.staticCachedTransformTo.transform;
            }
            
            const parentTransform = nextDynamicFrame.getTransformTo(targetFrame, nextDynamicFrame.getTransformScratch(targetFrame));
            const cachedTransform = this.staticCachedTransformTo.transform;

            // Combine the cached transform with parent transform
            const combinedRotationMatrix = Matrix.matrixMultiply(
                parentTransform.rotationMatrix, 
                cachedTransform.rotationMatrix,
                this.dynamicPreAllocatedRotationMatrix
            );
            const rotatedTranslation = Frame.applyRotationMatrix(
                cachedTransform.translation,
                parentTransform.rotationMatrix,
                this.preAllocatedRotatedTranslation1
            );

            const translationX =  parentTransform.translation.x + rotatedTranslation.x;
            const translationY = parentTransform.translation.y + rotatedTranslation.y;
            const translationZ = parentTransform.translation.z + rotatedTranslation.z;

            if (out) {
                // Copy combined rotation matrix to out
                out.rotationMatrix[0][0] = combinedRotationMatrix[0][0];
                out.rotationMatrix[0][1] = combinedRotationMatrix[0][1];
                out.rotationMatrix[0][2] = combinedRotationMatrix[0][2];
                out.rotationMatrix[1][0] = combinedRotationMatrix[1][0];
                out.rotationMatrix[1][1] = combinedRotationMatrix[1][1];
                out.rotationMatrix[1][2] = combinedRotationMatrix[1][2];
                out.rotationMatrix[2][0] = combinedRotationMatrix[2][0];
                out.rotationMatrix[2][1] = combinedRotationMatrix[2][1];
                out.rotationMatrix[2][2] = combinedRotationMatrix[2][2];
                // Copy combined translation to out
                out.translation.x = translationX;
                out.translation.y = translationY;
                out.translation.z = translationZ;
                
                // Cache the world transform if this is a transform to world
                if (targetFrame === null) {
                    this.dynamicCachedTransformTo = {
                        rotationMatrix: combinedRotationMatrix,
                        translation: {x: translationX, y: translationY, z: translationZ}
                    };
                }
                
                return out;
            }
            
            const compositeTransform = {
                rotationMatrix: combinedRotationMatrix,
                translation: {x: translationX, y: translationY, z: translationZ}
            };

            // Cache the world transform if this is a transform to world
            if (targetFrame === null) {
                this.dynamicCachedTransformTo = compositeTransform;
            }

            return compositeTransform;
        }

        // Calculate new transform
        if ((this.name && this.name === targetFrame) || targetFrame === this) {
            if (out) {
                // Copy identity matrix to out
                out.rotationMatrix[0][0] = 1; out.rotationMatrix[0][1] = 0; out.rotationMatrix[0][2] = 0;
                out.rotationMatrix[1][0] = 0; out.rotationMatrix[1][1] = 1; out.rotationMatrix[1][2] = 0;
                out.rotationMatrix[2][0] = 0; out.rotationMatrix[2][1] = 0; out.rotationMatrix[2][2] = 1;
                out.translation.x = 0; out.translation.y = 0; out.translation.z = 0;
                return out;
            }
            return {
                rotationMatrix: IDENTITY_MATRIX,
                translation: {x: 0, y: 0, z: 0}
            };
        } else if (this.parent === null) {
            if (out) {
                // copy this.rotationMatrix to out
                out.rotationMatrix[0][0] = this.rotationMatrix[0][0];
                out.rotationMatrix[0][1] = this.rotationMatrix[0][1];
                out.rotationMatrix[0][2] = this.rotationMatrix[0][2];
                out.rotationMatrix[1][0] = this.rotationMatrix[1][0];
                out.rotationMatrix[1][1] = this.rotationMatrix[1][1];
                out.rotationMatrix[1][2] = this.rotationMatrix[1][2];
                out.rotationMatrix[2][0] = this.rotationMatrix[2][0];
                out.rotationMatrix[2][1] = this.rotationMatrix[2][1];
                out.rotationMatrix[2][2] = this.rotationMatrix[2][2];
                // copy translation to out
                out.translation.x = this.translation.x;
                out.translation.y = this.translation.y;
                out.translation.z = this.translation.z;
                return out;
            }
            return {
                rotationMatrix: this.rotationMatrix,
                translation: this.translation
            };
        } else {
            const parentTransform = this.parent.getTransformTo(targetFrame, this.parent.getTransformScratch(targetFrame));
            const combinedRotationMatrix = Matrix.matrixMultiply(
                parentTransform.rotationMatrix,
                this.rotationMatrix,
                this.dynamicPreAllocatedRotationMatrix
            );
            const rotatedTranslation = Frame.applyRotationMatrix(
                this.translation,
                parentTransform.rotationMatrix,
                this.preAllocatedRotatedTranslation2
            );
            if (out) {
                // Copy combined rotation matrix to out
                out.rotationMatrix[0][0] = combinedRotationMatrix[0][0];
                out.rotationMatrix[0][1] = combinedRotationMatrix[0][1];
                out.rotationMatrix[0][2] = combinedRotationMatrix[0][2];
                out.rotationMatrix[1][0] = combinedRotationMatrix[1][0];
                out.rotationMatrix[1][1] = combinedRotationMatrix[1][1];
                out.rotationMatrix[1][2] = combinedRotationMatrix[1][2];
                out.rotationMatrix[2][0] = combinedRotationMatrix[2][0];
                out.rotationMatrix[2][1] = combinedRotationMatrix[2][1];
                out.rotationMatrix[2][2] = combinedRotationMatrix[2][2];
                // Copy combined translation to out
                out.translation.x = parentTransform.translation.x + rotatedTranslation.x;
                out.translation.y = parentTransform.translation.y + rotatedTranslation.y;
                out.translation.z = parentTransform.translation.z + rotatedTranslation.z;
                return out;
            }
            return {
                rotationMatrix: combinedRotationMatrix,
                translation: {
                    x: parentTransform.translation.x + rotatedTranslation.x,
                    y: parentTransform.translation.y + rotatedTranslation.y,
                    z: parentTransform.translation.z + rotatedTranslation.z
                }
            };
        }
    }

    // Transforms a point to the world frame or a target frame
    toWorld(point: Point3D, targetFrame: Frame | string | null = null, out: Point3D | null = null): Point3D {

        const compositeTransform = this.getTransformTo(targetFrame, this.getTransformScratch(targetFrame));

        // Apply the composite rotation to the point
        const rotatedPoint = Frame.applyRotationMatrix(point, compositeTransform.rotationMatrix, out);

        // Apply the composite translation
        if (out) {
            out.x = rotatedPoint.x + compositeTransform.translation.x;
            out.y = rotatedPoint.y + compositeTransform.translation.y;
            out.z = rotatedPoint.z + compositeTransform.translation.z;
            return out;
        } else {
            return {
                x: rotatedPoint.x + compositeTransform.translation.x,
                y: rotatedPoint.y + compositeTransform.translation.y,
                z: rotatedPoint.z + compositeTransform.translation.z
            };
        }
    }
}