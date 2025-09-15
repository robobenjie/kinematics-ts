import { Frame, KinematicChain, FrameType } from './frame';
import { 
    EigenWasmModule, 
    JacobianHandle, 
    createJacobianHandle, 
    destroyJacobianHandle, 
    jacobian 
} from './ik';

// Mock EigenWasmModule for testing
class MockEigenWasmModule implements EigenWasmModule {
    private memory: ArrayBuffer;
    private heap: Float64Array;
    private nextPtr: number = 1000; // Start allocations at offset 1000
    private allocations: Map<number, { rows: number, cols: number, dataPtr: number }> = new Map();

    constructor(heapSize: number = 1024 * 1024) { // 1MB default
        this.memory = new ArrayBuffer(heapSize);
        this.heap = new Float64Array(this.memory);
    }

    get HEAPF64(): Float64Array {
        return this.heap;
    }

    _MatrixXd_new(rows: number, cols: number): number {
        const ptr = this.nextPtr++;
        const dataSize = rows * cols;
        const dataPtr = this.nextPtr * 8; // Convert to byte offset
        this.nextPtr += dataSize;
        
        this.allocations.set(ptr, { rows, cols, dataPtr });
        
        // Initialize matrix to zeros
        const dataView = new Float64Array(this.memory, dataPtr, dataSize);
        dataView.fill(0);
        
        return ptr;
    }

    _MatrixXd_delete(ptr: number): void {
        this.allocations.delete(ptr);
    }

    _MatrixXd_rows(ptr: number): number {
        const allocation = this.allocations.get(ptr);
        return allocation ? allocation.rows : 0;
    }

    _MatrixXd_cols(ptr: number): number {
        const allocation = this.allocations.get(ptr);
        return allocation ? allocation.cols : 0;
    }

    _MatrixXd_data(ptr: number): number {
        const allocation = this.allocations.get(ptr);
        return allocation ? allocation.dataPtr : 0;
    }
}

describe('Jacobian IK Tests', () => {
    let mockModule: MockEigenWasmModule;

    beforeEach(() => {
        mockModule = new MockEigenWasmModule();
    });

    describe('JacobianHandle creation and cleanup', () => {
        it('should create and destroy a Jacobian handle', () => {
            const handle = createJacobianHandle(mockModule, 2);
            
            expect(handle.rows).toBe(6);
            expect(handle.cols).toBe(2);
            expect(handle.data).toBeInstanceOf(Float64Array);
            expect(handle.data.length).toBe(12); // 6 rows * 2 cols
            
            // Should not throw
            destroyJacobianHandle(mockModule, handle);
        });

        it('should have zero-initialized matrix data', () => {
            const handle = createJacobianHandle(mockModule, 3);
            
            for (let i = 0; i < handle.data.length; i++) {
                expect(handle.data[i]).toBe(0);
            }
            
            destroyJacobianHandle(mockModule, handle);
        });
    });

    describe('2D Planar Kinematic Chain Tests', () => {
        /**
         * Creates a simple 2-DOF planar robot arm in the XY plane:
         * 
         * Joint 1: Revolute about Z-axis at origin (shoulder)
         * Link 1: Length L1 = 1.0 along X-axis
         * Joint 2: Revolute about Z-axis (elbow) 
         * Link 2: Length L2 = 0.5 along X-axis
         * 
         * When both joints at 0°: end effector at (1.5, 0, 0)
         */
        function create2DPlanarArm(): KinematicChain {
            const base = new Frame(null);
            
            // Joint 1: Shoulder rotation about Z (θ1)
            const joint1 = base.rotate_about_z(0, 'shoulder', true);
            
            // Link 1: Translate 1.0 units along X
            const link1 = joint1.static_translate(1.0, 0, 0);
            
            // Joint 2: Elbow rotation about Z (θ2)  
            const joint2 = link1.rotate_about_z(0, 'elbow', true);
            
            // Link 2: Translate 0.5 units along X (end effector)
            const endEffector = joint2.static_translate(0.5, 0, 0);
            
            return new KinematicChain(endEffector);
        }

        it('should create a valid 2-DOF kinematic chain', () => {
            const chain = create2DPlanarArm();
            
            expect(chain.numJoints).toBe(2);
            expect(chain.jointFrames).toHaveLength(2);
            expect(chain.jointFrames[0].name).toBe('shoulder');
            expect(chain.jointFrames[1].name).toBe('elbow');
            expect(chain.jointFrames[0].type).toBe(FrameType.REVOLUTE);
            expect(chain.jointFrames[1].type).toBe(FrameType.REVOLUTE);
        });

        it('should have correct end effector position at zero configuration', () => {
            const chain = create2DPlanarArm();
            const endEffectorPos = chain.tip.toWorld({ x: 0, y: 0, z: 0 });
            
            expect(endEffectorPos.x).toBeCloseTo(1.5); // L1 + L2 = 1.0 + 0.5
            expect(endEffectorPos.y).toBeCloseTo(0);
            expect(endEffectorPos.z).toBeCloseTo(0);
        });

        it('should compute correct Jacobian at zero configuration', () => {
            const chain = create2DPlanarArm();
            const handle = createJacobianHandle(mockModule, 2);
            
            // Compute Jacobian at zero configuration
            jacobian(chain, handle);
            
            /**
             * Expected Jacobian at θ1 = 0, θ2 = 0:
             * End effector is at (1.5, 0, 0)
             * 
             * Joint 1 (shoulder): rotation about Z at origin (0,0,0)
             * - Angular velocity: ω1 = (0, 0, 1)
             * - Position from joint to end effector: r1 = (1.5, 0, 0)
             * - Linear velocity: v1 = ω1 × r1 = (0, 0, 1) × (1.5, 0, 0) = (0, 1.5, 0)
             * - Column 1: [0, 1.5, 0, 0, 0, 1]
             * 
             * Joint 2 (elbow): rotation about Z at (1.0, 0, 0)
             * - Angular velocity: ω2 = (0, 0, 1)  
             * - Position from joint to end effector: r2 = (0.5, 0, 0)
             * - Linear velocity: v2 = ω2 × r2 = (0, 0, 1) × (0.5, 0, 0) = (0, 0.5, 0)
             * - Column 2: [0, 0.5, 0, 0, 0, 1]
             */
            
            // Column 1 (shoulder joint)
            expect(handle.data[0]).toBeCloseTo(0);     // vx
            expect(handle.data[1]).toBeCloseTo(1.5);   // vy  
            expect(handle.data[2]).toBeCloseTo(0);     // vz
            expect(handle.data[3]).toBeCloseTo(0);     // ωx
            expect(handle.data[4]).toBeCloseTo(0);     // ωy
            expect(handle.data[5]).toBeCloseTo(1);     // ωz
            
            // Column 2 (elbow joint)  
            expect(handle.data[6]).toBeCloseTo(0);     // vx
            expect(handle.data[7]).toBeCloseTo(0.5);   // vy
            expect(handle.data[8]).toBeCloseTo(0);     // vz  
            expect(handle.data[9]).toBeCloseTo(0);     // ωx
            expect(handle.data[10]).toBeCloseTo(0);    // ωy
            expect(handle.data[11]).toBeCloseTo(1);    // ωz
            
            destroyJacobianHandle(mockModule, handle);
        });

        it('should compute correct Jacobian with shoulder at 90 degrees', () => {
            const chain = create2DPlanarArm();
            const handle = createJacobianHandle(mockModule, 2);
            
            // Set shoulder to 90 degrees (π/2 radians)
            chain.jointFrames[0].update_callback!(Math.PI / 2);
            
            // Recompute cached transforms
            chain.tip.reset();
            for (const frame of chain.jointFrames) {
                frame.reset();
            }
            
            jacobian(chain, handle);
            
            /**
             * Expected Jacobian at θ1 = 90°, θ2 = 0:
             * End effector is at (0, 1.5, 0)
             * 
             * Joint 1: rotation about Z at origin
             * - r1 = (0, 1.5, 0) 
             * - v1 = (0, 0, 1) × (0, 1.5, 0) = (-1.5, 0, 0)
             * - Column 1: [-1.5, 0, 0, 0, 0, 1]
             * 
             * Joint 2: rotation about Z at (0, 1.0, 0)
             * - r2 = (0, 0.5, 0)
             * - v2 = (0, 0, 1) × (0, 0.5, 0) = (-0.5, 0, 0)  
             * - Column 2: [-0.5, 0, 0, 0, 0, 1]
             */
            
            // Column 1 (shoulder joint)
            expect(handle.data[0]).toBeCloseTo(-1.5);  // vx
            expect(handle.data[1]).toBeCloseTo(0);     // vy
            expect(handle.data[2]).toBeCloseTo(0);     // vz
            expect(handle.data[5]).toBeCloseTo(1);     // ωz
            
            // Column 2 (elbow joint)
            expect(handle.data[6]).toBeCloseTo(-0.5);  // vx
            expect(handle.data[7]).toBeCloseTo(0);     // vy
            expect(handle.data[8]).toBeCloseTo(0);     // vz
            expect(handle.data[11]).toBeCloseTo(1);    // ωz
            
            destroyJacobianHandle(mockModule, handle);
        });

        it('should handle prismatic joints correctly', () => {
            // Create a simple 1-DOF prismatic robot
            const base = new Frame(null);
            const prismaticJoint = base.translate_x(0.5, 'slider');
            const endEffector = prismaticJoint.static_translate(0, 0, 0);
            
            const chain = new KinematicChain(endEffector);
            const handle = createJacobianHandle(mockModule, 1);
            
            jacobian(chain, handle);
            
            /**
             * Expected Jacobian for prismatic joint along X:
             * - Linear velocity: v = (1, 0, 0) (unit vector along X)
             * - Angular velocity: ω = (0, 0, 0) (no rotation)
             * - Column 1: [1, 0, 0, 0, 0, 0]
             */
            
            expect(handle.data[0]).toBeCloseTo(1);     // vx
            expect(handle.data[1]).toBeCloseTo(0);     // vy
            expect(handle.data[2]).toBeCloseTo(0);     // vz
            expect(handle.data[3]).toBeCloseTo(0);     // ωx
            expect(handle.data[4]).toBeCloseTo(0);     // ωy
            expect(handle.data[5]).toBeCloseTo(0);     // ωz
            
            destroyJacobianHandle(mockModule, handle);
        });
    });

    describe('Edge cases', () => {
        it('should handle empty kinematic chain', () => {
            const base = new Frame(null);
            const endEffector = base.static_translate(1, 0, 0);
            const chain = new KinematicChain(endEffector);
            
            expect(chain.numJoints).toBe(0);
            
            const handle = createJacobianHandle(mockModule, 0);
            const result = jacobian(chain, handle);
            
            expect(result).toBe(handle);
            destroyJacobianHandle(mockModule, handle);
        });

        it('should throw error for invalid matrix allocation', () => {
            // Mock a failure case
            const failingModule = {
                ...mockModule,
                _MatrixXd_new: () => 0 // Return null pointer
            } as unknown as EigenWasmModule;
            
            expect(() => createJacobianHandle(failingModule, 2)).toThrow('MatrixXd allocation failed');
        });
    });
});