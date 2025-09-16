import { Frame, Matrix } from './frame';

describe('Frame', () => {
    describe('Constructor', () => {
        it('should create a frame with default values', () => {
            const frame = new Frame();
            
            expect(frame.parent).toBeNull();
            expect(frame.translation).toEqual({ x: 0, y: 0, z: 0 });
            expect(frame.rotationMatrix).toEqual([
                [1, 0, 0],
                [0, 1, 0],
                [0, 0, 1]
            ]);
            expect(frame.name).toBeNull();
            expect(frame.dynamic).toBe(false);
            expect(frame.update_callback).toBeNull();
        });

        it('should create a frame with a parent', () => {
            const parent = new Frame();
            const child = new Frame(parent);
            
            expect(child.parent).toBe(parent);
        });
    });

    describe('Static Helper Methods', () => {
        describe('matrixMultiply', () => {
            it('should multiply two 3x3 matrices correctly', () => {
                const A: [[number, number, number], [number, number, number], [number, number, number]] = [
                    [1, 2, 3],
                    [4, 5, 6],
                    [7, 8, 9]
                ];
                const B: [[number, number, number], [number, number, number], [number, number, number]] = [
                    [9, 8, 7],
                    [6, 5, 4],
                    [3, 2, 1]
                ];
                
                const result = Matrix.matrixMultiply(A, B);
                
                expect(result).toEqual([
                    [30, 24, 18],
                    [84, 69, 54],
                    [138, 114, 90]
                ]);
            });

            it('should multiply with identity matrix', () => {
                const A: [[number, number, number], [number, number, number], [number, number, number]] = [
                    [1, 2, 3],
                    [4, 5, 6],
                    [7, 8, 9]
                ];
                const identity: [[number, number, number], [number, number, number], [number, number, number]] = [
                    [1, 0, 0],
                    [0, 1, 0],
                    [0, 0, 1]
                ];
                
                const result = Matrix.matrixMultiply(A, identity);
                
                expect(result).toEqual(A);
            });
        });

        describe('applyRotationMatrix', () => {
            it('should apply identity matrix correctly', () => {
                const point = { x: 1, y: 2, z: 3 };
                const identity: [[number, number, number], [number, number, number], [number, number, number]] = [
                    [1, 0, 0],
                    [0, 1, 0],
                    [0, 0, 1]
                ];
                
                const result = Frame.applyRotationMatrix(point, identity);
                
                expect(result).toEqual(point);
            });

            it('should rotate point around x-axis by 90 degrees', () => {
                const point = { x: 0, y: 1, z: 0 };
                const rotationMatrix: [[number, number, number], [number, number, number], [number, number, number]] = [
                    [1, 0, 0],
                    [0, 0, -1],
                    [0, 1, 0]
                ];
                
                const result = Frame.applyRotationMatrix(point, rotationMatrix);
                
                expect(result.x).toBeCloseTo(0);
                expect(result.y).toBeCloseTo(0);
                expect(result.z).toBeCloseTo(1);
            });
        });
    });

    describe('Rotation Matrix Generation', () => {
        describe('getRotationAboutX', () => {
            it('should generate identity matrix for 0 radians', () => {
                const frame = new Frame();
                const matrix = frame.getRotationAboutX(0);
                
                expect(matrix[0]).toEqual([1, 0, 0]);
                expect(matrix[1][0]).toBeCloseTo(0);
                expect(matrix[1][1]).toBeCloseTo(1);
                expect(matrix[1][2]).toBeCloseTo(0);
                expect(matrix[2][0]).toBeCloseTo(0);
                expect(matrix[2][1]).toBeCloseTo(0);
                expect(matrix[2][2]).toBeCloseTo(1);
            });

            it('should generate correct matrix for 90 degrees', () => {
                const frame = new Frame();
                const matrix = frame.getRotationAboutX(Math.PI / 2);
                
                expect(matrix[0]).toEqual([1, 0, 0]);
                expect(matrix[1][0]).toBeCloseTo(0);
                expect(matrix[1][1]).toBeCloseTo(0);
                expect(matrix[1][2]).toBeCloseTo(-1);
                expect(matrix[2][0]).toBeCloseTo(0);
                expect(matrix[2][1]).toBeCloseTo(1);
                expect(matrix[2][2]).toBeCloseTo(0);
            });
        });

        describe('getRotationAboutY', () => {
            it('should generate identity matrix for 0 radians', () => {
                const frame = new Frame();
                const matrix = frame.getRotationAboutY(0);
                
                expect(matrix[0][0]).toBeCloseTo(1);
                expect(matrix[0][1]).toBeCloseTo(0);
                expect(matrix[0][2]).toBeCloseTo(0);
                expect(matrix[1]).toEqual([0, 1, 0]);
                expect(matrix[2][0]).toBeCloseTo(0);
                expect(matrix[2][1]).toBeCloseTo(0);
                expect(matrix[2][2]).toBeCloseTo(1);
            });

            it('should generate correct matrix for 90 degrees', () => {
                const frame = new Frame();
                const matrix = frame.getRotationAboutY(Math.PI / 2);
                
                expect(matrix[0][0]).toBeCloseTo(0);
                expect(matrix[0][1]).toBeCloseTo(0);
                expect(matrix[0][2]).toBeCloseTo(1);
                expect(matrix[1]).toEqual([0, 1, 0]);
                expect(matrix[2][0]).toBeCloseTo(-1);
                expect(matrix[2][1]).toBeCloseTo(0);
                expect(matrix[2][2]).toBeCloseTo(0);
            });
        });

        describe('getRotationAboutZ', () => {
            it('should generate identity matrix for 0 radians', () => {
                const frame = new Frame();
                const matrix = frame.getRotationAboutZ(0);
                
                expect(matrix[0][0]).toBeCloseTo(1);
                expect(matrix[0][1]).toBeCloseTo(0);
                expect(matrix[0][2]).toBeCloseTo(0);
                expect(matrix[1][0]).toBeCloseTo(0);
                expect(matrix[1][1]).toBeCloseTo(1);
                expect(matrix[1][2]).toBeCloseTo(0);
                expect(matrix[2]).toEqual([0, 0, 1]);
            });

            it('should generate correct matrix for 90 degrees', () => {
                const frame = new Frame();
                const matrix = frame.getRotationAboutZ(Math.PI / 2);
                
                expect(matrix[0][0]).toBeCloseTo(0);
                expect(matrix[0][1]).toBeCloseTo(-1);
                expect(matrix[0][2]).toBeCloseTo(0);
                expect(matrix[1][0]).toBeCloseTo(1);
                expect(matrix[1][1]).toBeCloseTo(0);
                expect(matrix[1][2]).toBeCloseTo(0);
                expect(matrix[2]).toEqual([0, 0, 1]);
            });
        });
    });

    describe('Frame Transformations', () => {
        describe('rotate_about_x', () => {
            it('should create a new frame with x rotation', () => {
                const parent = new Frame();
                const child = parent.rotate_about_x(Math.PI / 2, 'rotated_x');
                
                expect(child.parent).toBe(parent);
                expect(child.name).toBe('rotated_x');
                expect(child.dynamic).toBe(false);
                expect(child.rotationMatrix[0]).toEqual([1, 0, 0]);
            });

            it('should create dynamic frame when specified', () => {
                const parent = new Frame();
                const child = parent.rotate_about_x(Math.PI / 2, 'dynamic_x', true);
                
                expect(child.dynamic).toBe(true);
                expect(child.update_callback).not.toBeNull();
            });
        });

        describe('rotate_about_y', () => {
            it('should create a new frame with y rotation', () => {
                const parent = new Frame();
                const child = parent.rotate_about_y(Math.PI / 2, 'rotated_y');
                
                expect(child.parent).toBe(parent);
                expect(child.name).toBe('rotated_y');
                expect(child.dynamic).toBe(false);
            });
        });

        describe('rotate_about_z', () => {
            it('should create a new frame with z rotation', () => {
                const parent = new Frame();
                const child = parent.rotate_about_z(Math.PI / 2, 'rotated_z');
                
                expect(child.parent).toBe(parent);
                expect(child.name).toBe('rotated_z');
                expect(child.dynamic).toBe(false);
            });
        });

        describe('translate_x', () => {
            it('should create a new frame with x translation', () => {
                const parent = new Frame();
                const child = parent.translate_x(1, 'translated_x');
                
                expect(child.parent).toBe(parent);
                expect(child.name).toBe('translated_x');
                expect(child.translation).toEqual({ x: 1, y: 0, z: 0 });
                expect(child.dynamic).toBe(true);
            });

            it('should create dynamic frame', () => {
                const parent = new Frame();
                const child = parent.translate_x(1, 'dynamic_translate_x');
                
                expect(child.dynamic).toBe(true);
                expect(child.update_callback).not.toBeNull();
            });
        });

        describe('static_translate', () => {
            it('should create a new frame with static translation', () => {
                const parent = new Frame();
                const child = parent.static_translate(1, 2, 3);
                
                expect(child.parent).toBe(parent);
                expect(child.translation).toEqual({ x: 1, y: 2, z: 3 });
                expect(child.dynamic).toBe(false);
            });
        });
    });

    describe('Transform Calculations', () => {
        describe('getTransformTo', () => {
            it('should return identity transform for same frame', () => {
                const frame = new Frame();
                const transform = frame.getTransformTo(frame);
                
                expect(transform.rotationMatrix).toEqual([
                    [1, 0, 0],
                    [0, 1, 0],
                    [0, 0, 1]
                ]);
                expect(transform.translation).toEqual({ x: 0, y: 0, z: 0 });
            });

            it('should return identity transform for null target (world frame) when frame has no parent', () => {
                const frame = new Frame();
                const transform = frame.getTransformTo(null);
                
                expect(transform.rotationMatrix).toEqual([
                    [1, 0, 0],
                    [0, 1, 0],
                    [0, 0, 1]
                ]);
                expect(transform.translation).toEqual({ x: 0, y: 0, z: 0 });
            });

            it('should calculate simple translation transform', () => {
                const parent = new Frame();
                const child = parent.static_translate(1, 2, 3);
                const transform = child.getTransformTo(null);
                
                expect(transform.translation).toEqual({ x: 1, y: 2, z: 3 });
                expect(transform.rotationMatrix).toEqual([
                    [1, 0, 0],
                    [0, 1, 0],
                    [0, 0, 1]
                ]);
            });

            it('should calculate chained translations', () => {
                const parent = new Frame();
                const child1 = parent.static_translate(1, 0, 0);
                const child2 = child1.static_translate(0, 2, 0);
                const transform = child2.getTransformTo(null);
                
                expect(transform.translation.x).toBeCloseTo(1);
                expect(transform.translation.y).toBeCloseTo(2);
                expect(transform.translation.z).toBeCloseTo(0);
            });
        });

        describe('toWorld', () => {
            it('should transform point with identity transform', () => {
                const frame = new Frame();
                const point = { x: 1, y: 2, z: 3 };
                const worldPoint = frame.toWorld(point);
                
                expect(worldPoint).toEqual(point);
            });

            it('should transform point with translation', () => {
                const parent = new Frame();
                const child = parent.static_translate(1, 2, 3);
                const point = { x: 0, y: 0, z: 0 };
                const worldPoint = child.toWorld(point);
                
                expect(worldPoint).toEqual({ x: 1, y: 2, z: 3 });
            });

            it('should transform point with rotation and translation', () => {
                const parent = new Frame();
                const rotated = parent.rotate_about_z(Math.PI / 2);
                const translated = rotated.static_translate(1, 0, 0);
                const point = { x: 1, y: 0, z: 0 };
                const worldPoint = translated.toWorld(point);
                
                expect(Math.abs(worldPoint.x)).toBeLessThan(1e-10);
                expect(worldPoint.y).toBeCloseTo(2, 10);
                expect(worldPoint.z).toBeCloseTo(0, 10);
            });
        });
    });

    describe('Cache Management', () => {
        describe('reset', () => {
            it('should clear dynamic cached transform', () => {
                const frame = new Frame();
                frame.dynamicCachedTransformTo = {
                    rotationMatrix: [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
                    translation: { x: 1, y: 2, z: 3 }
                };
                
                frame.reset();
                
                expect(frame.dynamicCachedTransformTo).toBeNull();
            });
        });

        describe('deepReset', () => {
            it('should clear static cached transform and propagate to parent', () => {
                const parent = new Frame();
                const child = new Frame(parent);
                
                parent.staticCachedTransformTo = {
                    frame: null,
                    transform: {
                        rotationMatrix: [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
                        translation: { x: 1, y: 2, z: 3 }
                    }
                };
                
                child.staticCachedTransformTo = {
                    frame: null,
                    transform: {
                        rotationMatrix: [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
                        translation: { x: 4, y: 5, z: 6 }
                    }
                };
                
                child.deepReset();
                
                expect(child.staticCachedTransformTo).toBeNull();
                expect(parent.staticCachedTransformTo).toBeNull();
            });
        });
    });
});