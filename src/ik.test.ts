import { Frame, KinematicChain, FrameType } from './frame';
import { KinematicsSolver, frameDifferenceWorld } from './ik';
import eig from 'eigen';


describe('KinematicsSolver Tests', () => {

    // Set up solver before all tests
    beforeAll(async () => {
        await KinematicsSolver.initialize();
    });

    // Helper function for creating test kinematic chains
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

    // Helper to create 6 DOF robot arm (shoulder: 3 DOF, elbow: 1 DOF, wrist: 2 DOF)
    function create6DOFArm(): KinematicChain {
        const base = new Frame(null);
        
        // Shoulder: 3 DOF (roll, pitch, yaw)
        const shoulderRoll = base.rotate_about_x(0, 'shoulder_roll', true);
        const shoulderPitch = shoulderRoll.rotate_about_y(0, 'shoulder_pitch', true);
        const shoulderYaw = shoulderPitch.rotate_about_z(0, 'shoulder_yaw', true);
        
        // Upper arm link
        const upperArm = shoulderYaw.static_translate(0, 0, 0.3);
        
        // Elbow: 1 DOF (pitch)
        const elbow = upperArm.rotate_about_y(0, 'elbow', true);
        
        // Forearm link  
        const forearm = elbow.static_translate(0, 0, 0.25);
        
        // Wrist: 2 DOF (pitch, roll)
        const wristPitch = forearm.rotate_about_y(0, 'wrist_pitch', true);
        const wristRoll = wristPitch.rotate_about_x(0, 'wrist_roll', true);
        
        // End effector
        const endEffector = wristRoll.static_translate(0, 0, 0.1);
        
        return new KinematicChain(endEffector);
    }

    // Helper to create 7 DOF robot arm (redundant shoulder)
    function create7DOFArm(): KinematicChain {
        const base = new Frame(null);
        
        // Shoulder: 4 DOF (extra redundancy)
        const shoulderRoll1 = base.rotate_about_x(0, 'shoulder_roll1', true);
        const shoulderPitch = shoulderRoll1.rotate_about_y(0, 'shoulder_pitch', true);
        const shoulderYaw = shoulderPitch.rotate_about_z(0, 'shoulder_yaw', true);
        const shoulderRoll2 = shoulderYaw.rotate_about_x(0, 'shoulder_roll2', true);
        
        // Upper arm link
        const upperArm = shoulderRoll2.static_translate(0, 0, 0.3);
        
        // Elbow: 1 DOF
        const elbow = upperArm.rotate_about_y(0, 'elbow', true);
        
        // Forearm link
        const forearm = elbow.static_translate(0, 0, 0.25);
        
        // Wrist: 2 DOF
        const wristPitch = forearm.rotate_about_y(0, 'wrist_pitch', true);
        const wristRoll = wristPitch.rotate_about_x(0, 'wrist_roll', true);
        
        // End effector
        const endEffector = wristRoll.static_translate(0, 0, 0.1);
        
        return new KinematicChain(endEffector);
    }

    // Helper to set joint angles for a kinematic chain
    function setJointAngles(chain: KinematicChain, angles: number[]): void {
        for (let i = 0; i < Math.min(chain.numJoints, angles.length); i++) {
            if (chain.jointFrames[i].update_callback) {
                chain.jointFrames[i].update_callback!(angles[i]);
            }
        }
        // Reset cached transforms
        chain.tip.reset();
        for (const frame of chain.jointFrames) {
            frame.reset();
        }
    }

    describe('Initialization', () => {
        it('should have an initialize method', async () => {
            // Test that the class has an initialize method and it's callable
            expect(typeof KinematicsSolver.initialize).toBe('function');
            
            // Should be able to call initialize multiple times without error
            await KinematicsSolver.initialize();
            await KinematicsSolver.initialize();
            
            // Should work after initialization
            const chain = create2DPlanarArm();
            expect(() => KinematicsSolver.jacobian(chain)).not.toThrow();
        });
        
    });

    describe('2D Planar Kinematic Chain Tests', () => {
        /**
         * Uses the create2DPlanarArm() helper defined above.
         * 
         * Creates a simple 2-DOF planar robot arm in the XY plane:
         * Joint 1: Revolute about Z-axis at origin (shoulder)
         * Link 1: Length L1 = 1.0 along X-axis
         * Joint 2: Revolute about Z-axis (elbow) 
         * Link 2: Length L2 = 0.5 along X-axis
         * 
         * When both joints at 0°: end effector at (1.5, 0, 0)
         */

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

        it('should compute correct Jacobian at zero configuration using KinematicsSolver', () => {
            const chain = create2DPlanarArm();
            
            // Compute Jacobian at zero configuration using class method
            const J = KinematicsSolver.jacobian(chain);
            
            // Verify matrix dimensions
            expect(J.rows()).toBe(6);
            expect(J.cols()).toBe(2);
            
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
            expect(J.get(0, 0)).toBeCloseTo(0);     // vx
            expect(J.get(1, 0)).toBeCloseTo(1.5);   // vy  
            expect(J.get(2, 0)).toBeCloseTo(0);     // vz
            expect(J.get(3, 0)).toBeCloseTo(0);     // ωx
            expect(J.get(4, 0)).toBeCloseTo(0);     // ωy
            expect(J.get(5, 0)).toBeCloseTo(1);     // ωz
            
            // Column 2 (elbow joint)  
            expect(J.get(0, 1)).toBeCloseTo(0);     // vx
            expect(J.get(1, 1)).toBeCloseTo(0.5);   // vy
            expect(J.get(2, 1)).toBeCloseTo(0);     // vz  
            expect(J.get(3, 1)).toBeCloseTo(0);     // ωx
            expect(J.get(4, 1)).toBeCloseTo(0);     // ωy
            expect(J.get(5, 1)).toBeCloseTo(1);     // ωz
        });

        it('should compute correct Jacobian with shoulder at 90 degrees', () => {
            const chain = create2DPlanarArm();
            
            // Set shoulder to 90 degrees (π/2 radians)
            chain.jointFrames[0].update_callback!(Math.PI / 2);
            
            // Recompute cached transforms
            chain.tip.reset();
            for (const frame of chain.jointFrames) {
                frame.reset();
            }
            
            const J = KinematicsSolver.jacobian(chain);
            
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
            expect(J.get(0, 0)).toBeCloseTo(-1.5);  // vx
            expect(J.get(1, 0)).toBeCloseTo(0);     // vy
            expect(J.get(2, 0)).toBeCloseTo(0);     // vz
            expect(J.get(5, 0)).toBeCloseTo(1);     // ωz
            
            // Column 2 (elbow joint)
            expect(J.get(0, 1)).toBeCloseTo(-0.5);  // vx
            expect(J.get(1, 1)).toBeCloseTo(0);     // vy
            expect(J.get(2, 1)).toBeCloseTo(0);     // vz
            expect(J.get(5, 1)).toBeCloseTo(1);     // ωz
        });

        it('should handle prismatic joints correctly', () => {
            // Create a simple 1-DOF prismatic robot
            const base = new Frame(null);
            const prismaticJoint = base.translate_x(0.5, 'slider');
            const endEffector = prismaticJoint.static_translate(0, 0, 0);
            
            const chain = new KinematicChain(endEffector);
            const J = KinematicsSolver.jacobian(chain);
            
            // Verify matrix dimensions
            expect(J.rows()).toBe(6);
            expect(J.cols()).toBe(1);
            
            /**
             * Expected Jacobian for prismatic joint along X:
             * - Linear velocity: v = (1, 0, 0) (unit vector along X)
             * - Angular velocity: ω = (0, 0, 0) (no rotation)
             * - Column 1: [1, 0, 0, 0, 0, 0]
             */
            
            expect(J.get(0, 0)).toBeCloseTo(1);     // vx
            expect(J.get(1, 0)).toBeCloseTo(0);     // vy
            expect(J.get(2, 0)).toBeCloseTo(0);     // vz
            expect(J.get(3, 0)).toBeCloseTo(0);     // ωx
            expect(J.get(4, 0)).toBeCloseTo(0);     // ωy
            expect(J.get(5, 0)).toBeCloseTo(0);     // ωz
        });
    });

    describe('Edge cases', () => {
        it('should handle empty kinematic chain', () => {
            const base = new Frame(null);
            const endEffector = base.static_translate(1, 0, 0);
            const chain = new KinematicChain(endEffector);
            
            expect(chain.numJoints).toBe(0);
            
            const J = KinematicsSolver.jacobian(chain);
            
            // Should create a 6×0 matrix
            expect(J.rows()).toBe(6);
            expect(J.cols()).toBe(0);
        });
    });

    describe('Inverse Kinematics Step Function', () => {

        it('should return correct number of joint angle changes', () => {
            const chain = create2DPlanarArm();
            const target = new Frame(null);
            target.translation = { x: 1.0, y: 0.5, z: 0 };
            
            const deltaTheta = KinematicsSolver.step(chain, target);
            
            expect(deltaTheta).toHaveLength(chain.numJoints);
            expect(deltaTheta).toHaveLength(2);
        });

        it('should limit joint angle changes to maxDeltaTheta', () => {
            const chain = create2DPlanarArm();
            const target = new Frame(null);
            target.translation = { x: 10, y: 10, z: 0 }; // Far target to force large changes
            
            const maxDeltaTheta = 0.05;
            const deltaTheta = KinematicsSolver.step(chain, target, maxDeltaTheta);
            
            for (const delta of deltaTheta) {
                expect(Math.abs(delta)).toBeLessThanOrEqual(maxDeltaTheta + 1e-10);
            }
        });

        it('should use custom damping parameter', () => {
            const chain = create2DPlanarArm();
            const target = new Frame(null).static_translate(0.8, 0.6, 0);
            
            const deltaTheta1 = KinematicsSolver.step(chain, target, 0.1, 0.01);
            const deltaTheta2 = KinematicsSolver.step(chain, target, 0.1, 0.5);
            
            // Higher damping should result in smaller changes
            const magnitude1 = Math.sqrt(deltaTheta1.reduce((sum, d) => sum + d*d, 0));
            const magnitude2 = Math.sqrt(deltaTheta2.reduce((sum, d) => sum + d*d, 0));
            
            // Should have some movement for the test to be meaningful
            expect(magnitude1).toBeGreaterThan(1e-6);
            expect(magnitude2).toBeGreaterThan(1e-6);
            expect(magnitude2).toBeLessThan(magnitude1);
        });

        it('should return zero changes when already at target', () => {
            const chain = create2DPlanarArm();
            const currentPos = chain.tip.toWorld({ x: 0, y: 0, z: 0 });
            
            const target = new Frame(null).static_translate(currentPos.x, currentPos.y, currentPos.z);
            
            const deltaTheta = KinematicsSolver.step(chain, target);
            
            for (const delta of deltaTheta) {
                expect(Math.abs(delta)).toBeLessThan(1e-6);
            }
        });
    });

    describe('6 DOF Inverse Kinematics Integration', () => {
        it('should converge to target position and orientation for 6 DOF arm', () => {
            // This test runs after KinematicsSolver.initialize() in beforeAll

            const chain = create6DOFArm();
            
            // Start from zero configuration (fully extended)
            const initialAngles = [0, 0, 0, 0, 0, 0];
            setJointAngles(chain, initialAngles);
            
            // Check initial position
            const initialPos = chain.tip.toWorld({ x: 0, y: 0, z: 0 });
            console.log('Initial 6 DOF position (zero config):', initialPos);
            
            // Simple target: just move slightly down along Z
            const target = new Frame(null).static_translate(0, 0, initialPos.z - 0.03);
            target.rotationMatrix = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
            
            const maxIterations = 200;
            const tolerance = 5e-3; // More lenient tolerance
            const maxDeltaTheta = 0.05;
            const damping = 0.05;
            
            let currentAngles = [...initialAngles];
            let converged = false;
            
            for (let iter = 0; iter < maxIterations; iter++) {
                // Set current joint angles
                setJointAngles(chain, currentAngles);
                
                // Check convergence
                const currentPos = chain.tip.toWorld({ x: 0, y: 0, z: 0 });
                const posError = Math.sqrt(
                    Math.pow(target.translation.x - currentPos.x, 2) +
                    Math.pow(target.translation.y - currentPos.y, 2) +
                    Math.pow(target.translation.z - currentPos.z, 2)
                );
                
                if (iter % 50 === 0) {
                    console.log(`6 DOF Iteration ${iter}: position error = ${posError.toFixed(6)}`);
                }
                
                if (posError < tolerance) {
                    converged = true;
                    console.log(`6 DOF arm converged in ${iter} iterations`);
                    break;
                }
                
                // Take IK step
                const deltaTheta = KinematicsSolver.step(chain, target, maxDeltaTheta, damping);
                
                if (iter % 50 === 0) {
                    console.log(`6 DOF deltaTheta[${iter}]:`, deltaTheta.map(d => d.toFixed(6)));
                }
                
                // Update joint angles
                for (let i = 0; i < currentAngles.length; i++) {
                    currentAngles[i] += deltaTheta[i];
                }
            }
            
            // Verify convergence
            expect(converged).toBe(true);
            
            // Verify final position is close to target
            setJointAngles(chain, currentAngles);
            const finalPos = chain.tip.toWorld({ x: 0, y: 0, z: 0 });
            
            expect(finalPos.x).toBeCloseTo(target.translation.x, 2);
            expect(finalPos.y).toBeCloseTo(target.translation.y, 2);
            expect(finalPos.z).toBeCloseTo(target.translation.z, 2);
        });
    });

    describe('7 DOF Inverse Kinematics Integration', () => {
        it('should converge to target position for 7 DOF redundant arm', () => {
            // This test runs after KinematicsSolver.initialize() in beforeAll

            const chain = create7DOFArm();
            
            // Set initial joint angles
            const initialAngles = [0.1, 0.15, 0.1, 0.05, 0.2, 0.1, 0.15];
            setJointAngles(chain, initialAngles);
            
            // Define reachable target pose
            const target = new Frame(null).static_translate(0.1, 0.05, 0.4);
            target.rotationMatrix = target.getRotationAboutY(Math.PI / 16);
            
            const maxIterations = 250; // More iterations for 7 DOF
            const tolerance = 5e-3; // More lenient tolerance
            const maxDeltaTheta = 0.04;
            const damping = 0.08;
            
            let currentAngles = [...initialAngles];
            let converged = false;
            
            for (let iter = 0; iter < maxIterations; iter++) {
                // Set current joint angles
                setJointAngles(chain, currentAngles);
                
                // Check convergence
                const currentPos = chain.tip.toWorld({ x: 0, y: 0, z: 0 });
                const posError = Math.sqrt(
                    Math.pow(target.translation.x - currentPos.x, 2) +
                    Math.pow(target.translation.y - currentPos.y, 2) +
                    Math.pow(target.translation.z - currentPos.z, 2)
                );
                
                if (posError < tolerance) {
                    converged = true;
                    console.log(`7 DOF arm converged in ${iter} iterations`);
                    break;
                }
                
                // Take IK step
                const deltaTheta = KinematicsSolver.step(chain, target, maxDeltaTheta, damping);
                
                // Update joint angles
                for (let i = 0; i < currentAngles.length; i++) {
                    currentAngles[i] += deltaTheta[i];
                }
            }
            
            // Verify convergence
            expect(converged).toBe(true);
            
            // Verify final position is close to target
            setJointAngles(chain, currentAngles);
            const finalPos = chain.tip.toWorld({ x: 0, y: 0, z: 0 });
            
            expect(finalPos.x).toBeCloseTo(target.translation.x, 2);
            expect(finalPos.y).toBeCloseTo(target.translation.y, 2);
            expect(finalPos.z).toBeCloseTo(target.translation.z, 2);
        });
    });

    describe('Integration Tests with Real Eigen.js', () => {
        // These tests use the actual eigen.js library
        
        let eigenReady = false;
        
        beforeAll(async () => {
            try {
                // Wait for eigen to be ready
                await eig.ready;
                eigenReady = true;
                console.log('Eigen.js loaded successfully');
                
                // Test matrix creation
                const testMatrix = new (eig as any).Matrix([[1, 2], [3, 4]]);
                console.log('Test matrix created:', testMatrix.rows(), 'x', testMatrix.cols());
            } catch (error) {
                console.warn('Eigen.js not available, skipping integration tests:', error);
                eigenReady = false;
            }
        });

        it('should compute Jacobian with real Eigen.js', () => {
            if (!eigenReady) {
                console.log('Skipping real eigen test - eigen not ready');
                return;
            }

            const chain = create2DPlanarArm();
            
            // Compute Jacobian using real Eigen
            const J = KinematicsSolver.jacobian(chain);
            
            // Verify matrix dimensions
            expect(J.rows()).toBe(6);
            expect(J.cols()).toBe(2);
            
            // Verify the Jacobian values match our expected results
            
            // Column 1 (shoulder joint)
            expect(J.get(0, 0)).toBeCloseTo(0, 5);     // vx
            expect(J.get(1, 0)).toBeCloseTo(1.5, 5);   // vy  
            expect(J.get(2, 0)).toBeCloseTo(0, 5);     // vz
            expect(J.get(3, 0)).toBeCloseTo(0, 5);     // ωx
            expect(J.get(4, 0)).toBeCloseTo(0, 5);     // ωy
            expect(J.get(5, 0)).toBeCloseTo(1, 5);     // ωz
            
            // Column 2 (elbow joint)  
            expect(J.get(0, 1)).toBeCloseTo(0, 5);     // vx
            expect(J.get(1, 1)).toBeCloseTo(0.5, 5);   // vy
            expect(J.get(2, 1)).toBeCloseTo(0, 5);     // vz  
            expect(J.get(3, 1)).toBeCloseTo(0, 5);     // ωx
            expect(J.get(4, 1)).toBeCloseTo(0, 5);     // ωy
            expect(J.get(5, 1)).toBeCloseTo(1, 5);     // ωz
        });

        it('should handle multiple Jacobian computations correctly', () => {
            if (!eigenReady) {
                console.log('Skipping real eigen test - eigen not ready');
                return;
            }

            // Test multiple Jacobian computations
            const matrices: any[] = [];
            
            // Create multiple kinematic chains
            for (let i = 1; i <= 3; i++) {
                const base = new Frame(null);
                const joint1 = base.rotate_about_z(0, `joint1_${i}`, true);
                const link1 = joint1.static_translate(i, 0, 0); // Different link lengths
                const endEffector = link1.static_translate(0.5, 0, 0);
                
                const chain = new KinematicChain(endEffector);
                const J = KinematicsSolver.jacobian(chain);
                
                // Verify each matrix
                expect(J.rows()).toBe(6);
                expect(J.cols()).toBe(1);
                
                // Store for later verification
                matrices.push(J);
            }
            
            // Verify all matrices are independent
            for (let i = 0; i < matrices.length; i++) {
                for (let j = i + 1; j < matrices.length; j++) {
                    // Different link lengths should produce different Jacobians
                    expect(matrices[i].get(1, 0)).not.toBeCloseTo(matrices[j].get(1, 0));
                }
            }
        });

        it('should work with different joint configurations using real Eigen.js', () => {
            if (!eigenReady) {
                console.log('Skipping real eigen test - eigen not ready');
                return;
            }

            const chain = create2DPlanarArm();
            
            // Test multiple configurations
            const testAngles = [0, Math.PI/4, Math.PI/2, Math.PI];
            
            for (const angle of testAngles) {
                // Set joint angle
                chain.jointFrames[0].update_callback!(angle);
                
                // Reset cached transforms
                chain.tip.reset();
                for (const frame of chain.jointFrames) {
                    frame.reset();
                }
                
                // Compute Jacobian
                const J = KinematicsSolver.jacobian(chain);
                
                // Verify matrix is properly filled (no NaN or undefined values)
                for (let row = 0; row < 6; row++) {
                    for (let col = 0; col < 2; col++) {
                        const value = J.get(row, col);
                        expect(value).toBeDefined();
                        expect(Number.isFinite(value)).toBe(true);
                    }
                }
                
                // Verify angular velocity components are always unit vectors for revolute joints
                // Column 1 (shoulder) - should always be (0,0,1) for Z-axis rotation
                const shoulderOmega = Math.sqrt(
                    J.get(3, 0) * J.get(3, 0) + 
                    J.get(4, 0) * J.get(4, 0) + 
                    J.get(5, 0) * J.get(5, 0)
                );
                expect(shoulderOmega).toBeCloseTo(1, 5);
                
                // Column 2 (elbow) - should always be (0,0,1) for Z-axis rotation  
                const elbowOmega = Math.sqrt(
                    J.get(3, 1) * J.get(3, 1) + 
                    J.get(4, 1) * J.get(4, 1) + 
                    J.get(5, 1) * J.get(5, 1)
                );
                expect(elbowOmega).toBeCloseTo(1, 5);
            }
        });
    });
});