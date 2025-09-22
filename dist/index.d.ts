export interface Vector2D {
    x: number;
    y: number;
}
export interface KinematicState {
    position: Vector2D;
    velocity: Vector2D;
    acceleration: Vector2D;
}
export declare class Kinematics {
    static calculatePosition(initialPosition: Vector2D, velocity: Vector2D, acceleration: Vector2D, time: number): Vector2D;
    static calculateVelocity(initialVelocity: Vector2D, acceleration: Vector2D, time: number): Vector2D;
    static projectileMotion(initialPosition: Vector2D, initialVelocity: Vector2D, gravity: number | undefined, time: number): KinematicState;
}
export * from './frame';
export * from './renderer';
//# sourceMappingURL=index.d.ts.map