"use strict";
Object.defineProperty(exports, "__esModule", { value: true });
exports.Kinematics = void 0;
class Kinematics {
    static calculatePosition(initialPosition, velocity, acceleration, time) {
        return {
            x: initialPosition.x + velocity.x * time + 0.5 * acceleration.x * time * time,
            y: initialPosition.y + velocity.y * time + 0.5 * acceleration.y * time * time,
        };
    }
    static calculateVelocity(initialVelocity, acceleration, time) {
        return {
            x: initialVelocity.x + acceleration.x * time,
            y: initialVelocity.y + acceleration.y * time,
        };
    }
    static projectileMotion(initialPosition, initialVelocity, gravity = 9.81, time) {
        const acceleration = { x: 0, y: -gravity };
        return {
            position: this.calculatePosition(initialPosition, initialVelocity, acceleration, time),
            velocity: this.calculateVelocity(initialVelocity, acceleration, time),
            acceleration,
        };
    }
}
exports.Kinematics = Kinematics;
//# sourceMappingURL=index.js.map