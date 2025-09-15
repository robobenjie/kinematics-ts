export interface Point3D {
    x: number;
    y: number;
    z: number;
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
export declare class KinematicChain {
    numJoints: number;
    jointFrames: Frame[];
    tip: Frame;
    constructor(tip: Frame);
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
    constructor(parent?: Frame | null);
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
    static matrixMultiply(A: Matrix3x3, B: Matrix3x3, out?: Matrix3x3 | null): Matrix3x3;
    static applyRotationMatrix(point: Point3D, rotationMatrix: Matrix3x3, out?: Point3D | null): Point3D;
    getTransformTo(targetFrame?: Frame | string | null, out?: Transform | null): Transform;
    toWorld(point: Point3D, targetFrame?: Frame | string | null, out?: Point3D | null): Point3D;
}
export {};
//# sourceMappingURL=frame.d.ts.map