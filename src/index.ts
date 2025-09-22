export interface Vector2D {
  x: number;
  y: number;
}

export interface KinematicState {
  position: Vector2D;
  velocity: Vector2D;
  acceleration: Vector2D;
}

export class Kinematics {
  static calculatePosition(
    initialPosition: Vector2D,
    velocity: Vector2D,
    acceleration: Vector2D,
    time: number
  ): Vector2D {
    return {
      x: initialPosition.x + velocity.x * time + 0.5 * acceleration.x * time * time,
      y: initialPosition.y + velocity.y * time + 0.5 * acceleration.y * time * time,
    };
  }

  static calculateVelocity(
    initialVelocity: Vector2D,
    acceleration: Vector2D,
    time: number
  ): Vector2D {
    return {
      x: initialVelocity.x + acceleration.x * time,
      y: initialVelocity.y + acceleration.y * time,
    };
  }

  static projectileMotion(
    initialPosition: Vector2D,
    initialVelocity: Vector2D,
    gravity: number = 9.81,
    time: number
  ): KinematicState {
    const acceleration = { x: 0, y: -gravity };
    
    return {
      position: this.calculatePosition(initialPosition, initialVelocity, acceleration, time),
      velocity: this.calculateVelocity(initialVelocity, acceleration, time),
      acceleration,
    };
  }
}

// Export frame and renderer classes
export * from './frame';
export * from './renderer';
// Note: IK exports are available via separate import to avoid bundling eigen in main export