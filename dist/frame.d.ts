export declare class Frame {
    constructor(parent?: null);
    reset(): void;
    deepReset(): void;
    getTransformScratch(targetFrame: any): any;
    calculateStaticCachedTransformTo(): void;
    getRotationAboutX(rad: any, out?: null): number[][];
    getRotationAboutY(rad: any, out?: null): number[][];
    getRotationAboutZ(rad: any, out?: null): number[][];
    rotate_about_x(rad: any, name?: null, dynamic?: boolean): Frame;
    rotate_about_y(rad: any, name?: null, dynamic?: boolean): Frame;
    rotate_about_z(rad: any, name?: null, dynamic?: boolean): Frame;
    translate(x: any, y: any, z: any, name?: null, dynamic?: boolean): Frame;
    static matrixMultiply(A: any, B: any, out?: null): number[][];
    static applyRotationMatrix(point: any, rotationMatrix: any, out?: null): {
        x: number;
        y: number;
        z: number;
    };
    getTransformTo(targetFrame?: null, out?: null): any;
    toWorld(point: any, targetFrame?: null, out?: null): {
        x: any;
        y: any;
        z: any;
    };
}
//# sourceMappingURL=frame.d.ts.map