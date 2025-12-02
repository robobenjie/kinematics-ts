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
export declare const Vector3D: {
    dotProduct(v1: Vector3D, v2: Vector3D): number;
};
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
export declare const Matrix: {
    transpose(m: Matrix3x3, out?: Matrix3x3 | null): Matrix3x3;
    matrixMultiply(A: Matrix3x3, B: Matrix3x3, out?: Matrix3x3 | null): Matrix3x3;
    quaternion(m: Matrix3x3, out?: {
        x: number;
        y: number;
        z: number;
        w: number;
    } | null): {
        x: number;
        y: number;
        z: number;
        w: number;
    };
};
export declare const Quaternion: {
    multiply(q1: {
        x: number;
        y: number;
        z: number;
        w: number;
    }, q2: {
        x: number;
        y: number;
        z: number;
        w: number;
    }, out?: {
        x: number;
        y: number;
        z: number;
        w: number;
    } | null): {
        x: number;
        y: number;
        z: number;
        w: number;
    };
    inverse(q: {
        x: number;
        y: number;
        z: number;
        w: number;
    }, out?: {
        x: number;
        y: number;
        z: number;
        w: number;
    } | null): {
        x: number;
        y: number;
        z: number;
        w: number;
    };
    normalize(q: {
        x: number;
        y: number;
        z: number;
        w: number;
    }, out?: {
        x: number;
        y: number;
        z: number;
        w: number;
    } | null): {
        x: number;
        y: number;
        z: number;
        w: number;
    };
    difference(target: {
        x: number;
        y: number;
        z: number;
        w: number;
    }, current: {
        x: number;
        y: number;
        z: number;
        w: number;
    }, out?: {
        x: number;
        y: number;
        z: number;
        w: number;
    } | null): {
        x: number;
        y: number;
        z: number;
        w: number;
    };
};
export declare class KinematicChain {
    numJoints: number;
    jointFrames: Frame[];
    tip: Frame;
    constructor(tip: Frame);
    setJointAngles(angles: number[]): void;
    getJointAngles(): number[];
    getTipPosition(jointAngles?: number[] | null): Point3D;
    reset(): void;
    deepReset(): void;
}
export declare enum FrameType {
    PRISMATIC = 0,
    REVOLUTE = 1,
    STATIC = 2
}
export declare class Frame {
    parent: Frame | null;
    translation: Point3D;
    rotationMatrix: Matrix3x3;
    name: string | null;
    staticCachedTransformTo: CachedTransformTo | null;
    dynamicCachedTransformTo: Transform | null;
    dynamicPreAllocatedRotationMatrix: Matrix3x3;
    preAllocatedRotatedTranslation1: Point3D;
    preAllocatedRotatedTranslation2: Point3D;
    transformScratchObjects: {
        [key: string]: Transform;
    };
    dynamic: boolean;
    update_callback: UpdateCallback | null;
    type: FrameType;
    jointUnitVector: Point3D;
    jointAngle: number;
    constructor(parent?: Frame | null);
    static fromTransform(transform: Transform, parent?: Frame | null): Frame;
    reset(): void;
    deepReset(): void;
    getTransformScratch(targetFrame: Frame | string | null): Transform;
    calculateStaticCachedTransformTo(): void;
    getRotationAboutX(rad: number, out?: Matrix3x3 | null): Matrix3x3;
    getRotationAboutY(rad: number, out?: Matrix3x3 | null): Matrix3x3;
    getRotationAboutZ(rad: number, out?: Matrix3x3 | null): Matrix3x3;
    rotate_about_x(rad: number, name?: string | null, dynamic?: boolean): Frame;
    rotate_about_y(rad: number, name?: string | null, dynamic?: boolean): Frame;
    rotate_about_z(rad: number, name?: string | null, dynamic?: boolean): Frame;
    static_translate(x: number, y: number, z: number): Frame;
    translate_x(x: number, name: string): Frame;
    translate_y(y: number, name: string): Frame;
    translate_z(z: number, name: string): Frame;
    static applyRotationMatrix(point: Point3D, rotationMatrix: Matrix3x3, out?: Point3D | null): Point3D;
    getTransformTo(targetFrame?: Frame | string | null, out?: Transform | null): Transform;
    toWorld(point: Point3D, targetFrame?: Frame | string | null, out?: Point3D | null): Point3D;
}
export {};
//# sourceMappingURL=frame.d.ts.map