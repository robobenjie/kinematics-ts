import { Kinematics, Vector2D } from './index';

describe('Kinematics', () => {
    describe('calculatePosition', () => {
        it('should calculate position correctly', () => {
            const initialPosition = { x: 0, y: 0 };
            const velocity = { x: 10, y: 5 };
            const acceleration = { x: 2, y: 1 };
            const time = 2;

            const result = Kinematics.calculatePosition(initialPosition, velocity, acceleration, time);

            expect(result.x).toBe(24); // 0 + 10*2 + 0.5*2*2*2
            expect(result.y).toBe(12); // 0 + 5*2 + 0.5*1*2*2
        });
    });
});
