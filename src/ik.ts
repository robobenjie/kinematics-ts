import { Frame, KinematicChain, FrameType, Point3D } from "./frame";

// Minimal TS types for an Eigen-WASM module
export interface EigenWasmModule {
  HEAPF64: Float64Array;               // view over the WASM heap (bytes/8)
  _MatrixXd_new(rows: number, cols: number): number;     // returns pointer to MatrixXd
  _MatrixXd_delete(ptr: number): void;
  _MatrixXd_rows(ptr: number): number;
  _MatrixXd_cols(ptr: number): number;
  _MatrixXd_data(ptr: number): number; // returns pointer to contiguous double* data
  // (optional) _setZero, _setConstant, etc., if your build exposes them
}

export type JacobianHandle = {
  ptr: number;              // MatrixXd* (opaque pointer)
  dataPtr: number;          // double* inside MatrixXd
  data: Float64Array;       // typed view onto the matrix storage (no copies)
  rows: 6;                  // always 6 for spatial Jacobian
  cols: number;             // = n (joints)
};

/**
 * Pre-allocate a reusable 6×n Jacobian matrix in WASM
 * @param mod The Eigen WASM module
 * @param n Number of joints (columns)
 * @returns Handle to the pre-allocated Jacobian matrix
 */
export function createJacobianHandle(mod: EigenWasmModule, n: number): JacobianHandle {
  const rows = 6;
  const ptr = mod._MatrixXd_new(rows, n);
  if (!ptr) throw new Error("MatrixXd allocation failed");

  const dataPtrBytes = mod._MatrixXd_data(ptr); // byte address
  // Eigen's MatrixXd is contiguous column-major doubles:
  const length = rows * n;
  const data = new Float64Array(
    mod.HEAPF64.buffer,
    dataPtrBytes,           // byte offset into heap
    length
  );

  return { ptr, dataPtr: dataPtrBytes, data, rows: 6, cols: n };
}

/**
 * Destroy the pre-allocated Jacobian matrix
 * @param mod The Eigen WASM module
 * @param J The Jacobian handle to destroy
 */
export function destroyJacobianHandle(mod: EigenWasmModule, J: JacobianHandle): void {
  mod._MatrixXd_delete(J.ptr);
}

/**
 * Fill column c with the 6 entries J[0..5, c] in column-major format
 * @param J The Jacobian handle
 * @param c Column index (joint index)
 * @param col Array of 6 values: [vx, vy, vz, wx, wy, wz]
 */
export function setJacobianColumn(J: JacobianHandle, c: number, col: number[]): void {
  const base = c * J.rows; // = c*6
  // Expect col.length === 6: [vx, vy, vz, wx, wy, wz]
  for (let r = 0; r < 6; r++) {
    J.data[base + r] = col[r];
  }
}

/**
 * Computes the Jacobian matrix for inverse kinematics
 * @param frame The end effector frame
 * @param J Pre-allocated Jacobian handle to fill (avoids garbage creation)
 * @returns The filled Jacobian handle
 */
export function jacobian(kinematicChain: KinematicChain, J: JacobianHandle): JacobianHandle {
  const toolPositionInWorld = kinematicChain.tip.toWorld({x: 0, y: 0, z: 0});

  for (let i = 0; i < kinematicChain.numJoints; i++) {
    const jointFrame = kinematicChain.jointFrames[i];
    const jointUnitVector = jointFrame.jointUnitVector;
    const jointType = jointFrame.type;
    if (jointType === FrameType.REVOLUTE) {
      const rotationAxis = {x: jointUnitVector.x, y: jointUnitVector.y, z: jointUnitVector.z};
      const transformToWorld = jointFrame.getTransformTo();
      const rotationAxisInWorldFrame = Frame.applyRotationMatrix(rotationAxis, transformToWorld.rotationMatrix);
      const deltaPosition = {x: toolPositionInWorld.x - transformToWorld.translation.x, y: toolPositionInWorld.y - transformToWorld.translation.y, z: toolPositionInWorld.z - transformToWorld.translation.z};
      const rotationAxisInWorldFrameCrossProduct = {
          x: rotationAxisInWorldFrame.y * deltaPosition.z - rotationAxisInWorldFrame.z * deltaPosition.y,
          y: rotationAxisInWorldFrame.z * deltaPosition.x - rotationAxisInWorldFrame.x * deltaPosition.z, 
          z: rotationAxisInWorldFrame.x * deltaPosition.y - rotationAxisInWorldFrame.y * deltaPosition.x
        };
        setJacobianColumn(J, i, 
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
      setJacobianColumn(J, i, [prismaticAxisInWorldFrame.x, prismaticAxisInWorldFrame.y, prismaticAxisInWorldFrame.z, 0, 0, 0]);
    } 
  }
  return J;
} 