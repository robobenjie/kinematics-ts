import { Frame, KinematicChain, FrameType, Point3D, Matrix, Quaternion } from "./frame";
import { Goal } from "./goals";
import eig from "eigen";


export function printMatrix(matrix: eig.Matrix): void {
  const rows: number[][] = [];
  for (let i = 0; i < matrix.rows(); i++) {
    const row: number[] = [];
    for (let j = 0; j < matrix.cols(); j++) {
      row.push(matrix.get(i, j));
    }
    rows.push(row);
  }
  console.log(rows.map(row => row.map(n => n.toPrecision(3)).join("\t")).join("\n"));
}


export function frameDifferenceWorld(target: Frame, current: Frame): number[] {
  const targetTransform = target.static_translate(0,0,0).getTransformTo();
  const currentTransform = current.static_translate(0,0,0).getTransformTo();

  const R_current = currentTransform.rotationMatrix;
  const R_target = targetTransform.rotationMatrix;

  // Quaternion approximation for rotation difference
  const q_current = Matrix.quaternion(R_current);
  const q_target = Matrix.quaternion(R_target);

  const q_difference = Quaternion.difference(q_target, q_current);

  const difference = [
    targetTransform.translation.x - currentTransform.translation.x,
    targetTransform.translation.y - currentTransform.translation.y,
    targetTransform.translation.z - currentTransform.translation.z,
    .5 * q_difference.x,
    .5 * q_difference.y,
    .5 * q_difference.z
  ];
  return difference;
}

export function positionDifferenceWorld(target: Frame, current: Frame): number[] {
  const targetTransform = target.getTransformTo();
  const currentTransform = current.getTransformTo();
  const difference = [
    targetTransform.translation.x - currentTransform.translation.x,
    targetTransform.translation.y - currentTransform.translation.y,
    targetTransform.translation.z - currentTransform.translation.z,
    0,
    0,
    0
  ];
  return difference;
}



/**
 * KinematicsSolver provides methods for solving inverse kinematics problems
 */
export class KinematicsSolver {
  private static eigenReady = false;

  /**
   * Initialize the solver by ensuring eigen.js is ready
   * This must be called before using any solver methods
   */
  static async initialize(): Promise<void> {
    if (!KinematicsSolver.eigenReady) {
      await eig.ready;
      KinematicsSolver.eigenReady = true;
    }
  }

  /**
   * Fill column c with the 6 entries J[0..5, c]
   * @param J The Jacobian matrix
   * @param c Column index (joint index)
   * @param col Array of 6 values: [vx, vy, vz, wx, wy, wz]
   */
  private static setJacobianColumn(J: eig.Matrix, c: number, col: number[]): void {
    // Expect col.length === 6: [vx, vy, vz, wx, wy, wz]
    for (let r = 0; r < 6; r++) {
      J.set(r, c, col[r]);
    }
  }

  static step(
    kinematicChain: KinematicChain,
    goal: Goal,
    maxDeltaTheta: number = 0.01,
    damping: number = 0.05,
    posture = null,
    postureWeight = 0.01
    ): number[] {

    // Calculate the 6dof error
    kinematicChain.reset();
    const difference = goal.getError(kinematicChain.tip);
    const weights = goal.getErrorGradient(kinematicChain.tip);

    // Calculate the Jacobian matrix
    const jacobian = KinematicsSolver.jacobian(kinematicChain);
    for (let i = 0; i < 6; i++) {
      KinematicsSolver.multiplyRow(jacobian, i, weights[i]);
      difference[i] *= weights[i];
    }

    let startingError = 0;
    for (let i = 0; i < 6; i++) {
      startingError += difference[i] * difference[i] * weights[i] * weights[i];
    }
    startingError = Math.sqrt(startingError);
    

    // Calculate the SVD of the Jacobian matrix. Do not thin: we neen the nullspace projector.
    const svd = eig.Decompositions.svd(jacobian, false);

    // Calculate the pseudo-inverse of the Jacobian matrix
    // r = number of singular values (<= min(6, numJoints))
    const r = svd.sv.rows();

    const numJoints = kinematicChain.numJoints;
    const postureDeltaTheta = new Array(numJoints);
    if (posture != null) {
      // N = V * (I - Σ^† Σ) * V^T
      // Create and nJoints x numJoints identity matrix and fill the first n diagonal elements.
      const I_minus_Σdagger_Σ = eig.Matrix.identity(numJoints, numJoints)
      for (let i = 0; i < r; i++) {
          const s = svd.sv.get(i, 0);
          I_minus_Σdagger_Σ.set(i, i, damping * damping/ (s*s + damping * damping));
      }
      const NullspaceProjector = svd.V.matMul(I_minus_Σdagger_Σ).matMul(svd.V.transpose());
      const jointAngles = kinematicChain.getJointAngles();
      const postureError = new Array(numJoints);
      for (let i = 0; i < numJoints; i++) {
        postureError[i] = posture[i] - jointAngles[i];
      }
      const postureProjection =  NullspaceProjector.matMul(new eig.Matrix(postureError));
      for (let i = 0; i < numJoints; i++) {
        postureDeltaTheta[i] = postureWeight * postureProjection.get(i, 0);
      }
    }

  // 1. Project task error into U-basis
  let y = svd.U.transpose().matMul(new eig.Matrix(difference)); // 6×1

  // 2. Scale by damped reciprocals of singular values
  for (let i = 0; i < r; i++) {
    const s = svd.sv.get(i, 0);
    const scale = s / (s*s + damping*damping);   // σ / (σ²+λ²)
    const val = y.get(i, 0);
    y.set(i, 0, scale * val);
  }
  // Zero out any leftover dimensions beyond rank
  for (let i = r; i < y.rows(); i++) {
    y.set(i, 0, 0);
  }

  // 3. Reconstruct joint update using first r columns of V
  //    (V is nJ×nJ, but we only need [:,0..r-1])
  let deltaTheta = new eig.Matrix(numJoints, 1);
  for (let j = 0; j < numJoints; j++) {
    let sum = 0;
    for (let i = 0; i < r; i++) {
      sum += svd.V.get(j, i) * y.get(i, 0);
    }
    deltaTheta.set(j, 0, sum);
  }

    let dtheta: number[] = [];

    // Limit the change in the joint angles to the maximum allowed change
    for (let i = 0; i < deltaTheta.rows(); i++) {
      dtheta.push(deltaTheta.get(i, 0) + postureDeltaTheta[i]);
    }
    for (let i = 0; i < 4; i++) {
      const maxDeltaThetaFound = Math.max(...dtheta.map(x => Math.abs(x)));
      let maxDeltaThetaThisIteration = maxDeltaTheta / (i + 1);
      if (maxDeltaThetaFound > maxDeltaThetaThisIteration) {
        dtheta = dtheta.map(x => x * maxDeltaThetaThisIteration / maxDeltaThetaFound);
      }
      const currJointAngles = kinematicChain.getJointAngles();
      const endingJointAngles = dtheta.map((x, i) => currJointAngles[i] + x);
      kinematicChain.setJointAngles(endingJointAngles);
      const endingDifference = goal.getError(kinematicChain.tip);
      let endingError = 0;
      for (let i = 0; i < 6; i++) {
        endingError += endingDifference[i] * endingDifference[i] * weights[i] * weights[i] * weights[i] * weights[i];
      }
      endingError = Math.sqrt(endingError);
      kinematicChain.setJointAngles(currJointAngles);
      if (Math.random() < 0.05) {
        console.log("startingError: ", startingError, "endingError: ", endingError);
      }
      if (endingError <= startingError) {
        //return zeros:
        return dtheta;
      }
    }
    return new Array(numJoints).fill(0);
  }

  static multiplyRow(matrix: eig.Matrix, row: number, scalar: number): void {
    for (let i = 0; i < matrix.cols(); i++) {
      matrix.set(row, i, matrix.get(row, i) * scalar);
    }
  }

  /**
   * Computes the Jacobian matrix for inverse kinematics
   * @param kinematicChain The kinematic chain containing joint frames
   * @returns A 6×n Jacobian matrix where n is the number of joints
   */
  static jacobian(kinematicChain: KinematicChain): eig.Matrix {
    if (!KinematicsSolver.eigenReady) {
      throw new Error('KinematicsSolver must be initialized before use. Call KinematicsSolver.initialize() first.');
    }

    const n = kinematicChain.numJoints;
    // Create 6×n matrix filled with zeros using constructor
    const matrixData: number[][] = [];
    for (let i = 0; i < 6; i++) {
      matrixData[i] = new Array(n).fill(0);
    }
    // Access Matrix constructor at runtime
    const eigAny = eig as any;
    const J = new eigAny.Matrix(matrixData);
    const toolPositionInWorld = kinematicChain.tip.toWorld({x: 0, y: 0, z: 0});

    for (let i = 0; i < kinematicChain.numJoints; i++) {
      const jointFrame = kinematicChain.jointFrames[i];
      const jointUnitVector = jointFrame.jointUnitVector;
      const jointType = jointFrame.type;
      if (jointType === FrameType.REVOLUTE) {
        const rotationAxis = {x: jointUnitVector.x, y: jointUnitVector.y, z: jointUnitVector.z};
        const transformToWorld = jointFrame.getTransformTo();
        const jointPositionInWorld = jointFrame.toWorld({x: 0, y: 0, z: 0});
        const rotationAxisInWorldFrame = Frame.applyRotationMatrix(rotationAxis, transformToWorld.rotationMatrix);
        const deltaPosition = {x: toolPositionInWorld.x - jointPositionInWorld.x, y: toolPositionInWorld.y - jointPositionInWorld.y, z: toolPositionInWorld.z - jointPositionInWorld.z};
        const rotationAxisInWorldFrameCrossProduct = {
            x: rotationAxisInWorldFrame.y * deltaPosition.z - rotationAxisInWorldFrame.z * deltaPosition.y,
            y: rotationAxisInWorldFrame.z * deltaPosition.x - rotationAxisInWorldFrame.x * deltaPosition.z, 
            z: rotationAxisInWorldFrame.x * deltaPosition.y - rotationAxisInWorldFrame.y * deltaPosition.x
          };
          KinematicsSolver.setJacobianColumn(J, i, 
            [
              rotationAxisInWorldFrameCrossProduct.x, 
              rotationAxisInWorldFrameCrossProduct.y,
              rotationAxisInWorldFrameCrossProduct.z,
              rotationAxisInWorldFrame.x,
              rotationAxisInWorldFrame.y,
              rotationAxisInWorldFrame.z
            ]);
      } else if (jointType === FrameType.PRISMATIC) {
        const transformToWorld = jointFrame.getTransformTo();
        const prismaticAxisInWorldFrame = Frame.applyRotationMatrix(jointUnitVector, transformToWorld.rotationMatrix);
        KinematicsSolver.setJacobianColumn(J, i, [prismaticAxisInWorldFrame.x, prismaticAxisInWorldFrame.y, prismaticAxisInWorldFrame.z, 0, 0, 0]);
      } 
    }
    return J;
  }
}