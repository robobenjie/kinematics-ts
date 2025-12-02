import { Frame, KinematicChain, FrameType, Point3D, Vector3D, Matrix, Quaternion } from "./frame";
/*
Example goals:

Position:
  - point(position: Vector3D)
  - onSphere(center: Vector3D, distance: number)
  - inSphere(center: Vector3D, distance: number)
  - onCylendar(frame: Frame, radius: number, minZ: number, maxZ: number)
  - inCylendar(frame: Frame, radius: number, minZ: number, maxZ: number)
  - onCircle(center: Vector3D, radius: number)
  - inCircle(center: Vector3D, radius: number)
  - onRectangle(frame: Frame, minX: number, maxX: number, minY: number, maxY: number)
  - inRectangle(frame: Frame, minX: number, maxX: number, minY: number, maxY: number)
  - Line(frame: Frame, p1: Vector3D, p2: Vector3D)

Orientation:
  - exact(frame: Frame, orientation: Quaternion)
  - pointTowardPoint(frame: Frame, targetPoint: Vector3D, axis: Vector3D, orthogonalTask)
  - pointTowardLine(frame: Frame, axis: Vector3D, orthogonalTask)

  OrthogonalTasks:
    - None
    - align(worldVector: Vector3D, toolVector: Vector3D)

  Modifiers:
    - freeRotateToolAxis(axis: Vector3D)
    - freeRotateWorldAxis(axis: Vector3D)
    - toleranceAboutToolAxis(axis: Vector3D, tolerance: number)
    - toleranceAboutWorldAxis(axis: Vector3D, tolerance: number)

*/
export class Goal {
    constructor(private positionGoal: PositionGoal, private orientationGoal: OrientationGoal, private positionWeight: number = 1, private orientationWeight: number = 0.5) {
    }

    getError(current: Frame): number[] {
        const positionError = this.positionGoal.getError(current);
        const orientationError = this.orientationGoal.getError(current);
        return [this.positionWeight * positionError.x, this.positionWeight * positionError.y, this.positionWeight * positionError.z, this.orientationWeight * orientationError.x, this.orientationWeight * orientationError.y, this.orientationWeight * orientationError.z];
    }

    getErrorGradient(current: Frame): number[] {
        const positionGradient = this.positionGoal.getErrorGradient(current);
        const orientationGradient = this.orientationGoal.getErrorGradient(current);
        return [this.positionWeight * positionGradient.x, this.positionWeight * positionGradient.y, this.positionWeight * positionGradient.z, this.orientationWeight * orientationGradient.x, this.orientationWeight * orientationGradient.y, this.orientationWeight * orientationGradient.z];
    }
}


export abstract class PositionGoal {
    abstract getError(current: Frame): Vector3D;
    abstract getErrorGradient(current: Frame): Vector3D;
    getFrameTranslation(current: Frame): Point3D {
        const currentTransform = current.static_translate(0,0,0).getTransformTo();
        return {x: currentTransform.translation.x, y: currentTransform.translation.y, z: currentTransform.translation.z};
    }
}

export class PointGoal extends PositionGoal {
    constructor(private frame: Frame) {
        super();
    }
    getError(frame: Frame): Vector3D {
        const targetTranslation = this.getFrameTranslation(this.frame);
        const currentTranslation = this.getFrameTranslation(frame);
        return {x: targetTranslation.x - currentTranslation.x, y: targetTranslation.y - currentTranslation.y, z: targetTranslation.z - currentTranslation.z};
    }
    getErrorGradient(frame: Frame): Vector3D {
        return {x: 1, y: 1, z: 1};
    }
}

export class onSphereGoal extends PositionGoal {
    constructor(private center: Frame, private radius: number) {
        super();
    }
    getError(frame: Frame): Vector3D {
        const currentTranslation = this.getFrameTranslation(frame);
        const centerPosition = this.center.toWorld({x: 0, y: 0, z: 0});
        const vectorToCenter = {x: -centerPosition.x + currentTranslation.x, y: -centerPosition.y + currentTranslation.y, z: -centerPosition.z + currentTranslation.z};
        const distance = Math.sqrt(Vector3D.dotProduct(vectorToCenter, vectorToCenter));
        if (distance == 0) {
            return {x: 0, y: 0, z: 1};
        }
        const scale = this.radius / distance - 1;
        return {x: vectorToCenter.x * scale, y: vectorToCenter.y * scale, z: vectorToCenter.z * scale};
    }

    getErrorGradient(frame: Frame): Vector3D {
        const currentTranslation = this.getFrameTranslation(frame);
        const centerPosition = this.center.toWorld({x: 0, y: 0, z: 0});
        const vectorToCenter = {x: centerPosition.x - currentTranslation.x, y: centerPosition.y - currentTranslation.y, z: centerPosition.z - currentTranslation.z};
        const distance = Math.sqrt(Vector3D.dotProduct(vectorToCenter, vectorToCenter));
        if (distance == 0) {
            return {x: 0, y: 0, z: 0};
        }
        const sign = distance >= this.radius ? 1 : -1;
        return {x: sign * vectorToCenter.x, y: sign * vectorToCenter.y, z: sign * vectorToCenter.z};
    }
}

export class inSphereGoal extends PositionGoal {
    constructor(private center: Frame, private radius: number) {
        super();
    }
    getError(frame: Frame): Vector3D {
        const currentTranslation = this.getFrameTranslation(frame);
        const centerPosition = this.center.toWorld({x: 0, y: 0, z: 0});
        const vectorToCenter = {x: -centerPosition.x + currentTranslation.x, y: -centerPosition.y + currentTranslation.y, z: -centerPosition.z + currentTranslation.z};
        const distance = Math.sqrt(Vector3D.dotProduct(vectorToCenter, vectorToCenter));
        if (distance < this.radius) {

            return {x: 0, y: 0, z: 0};
        }
        const scale = this.radius / distance - 1;
        return {x: vectorToCenter.x * scale, y: vectorToCenter.y * scale, z: vectorToCenter.z * scale};
    }

    getErrorGradient(frame: Frame): Vector3D {
        const currentTranslation = this.getFrameTranslation(frame);
        const centerPosition = this.center.toWorld({x: 0, y: 0, z: 0});
        const vectorToCenter = {x: centerPosition.x - currentTranslation.x, y: centerPosition.y - currentTranslation.y, z: centerPosition.z - currentTranslation.z};
        const distance = Math.sqrt(Vector3D.dotProduct(vectorToCenter, vectorToCenter));
        if (distance < this.radius) {
            return {x: 0, y: 0, z: 0};
        }
        const sign = distance >= this.radius ? 1 : -1;
        return {x: sign * vectorToCenter.x, y: sign * vectorToCenter.y, z: sign * vectorToCenter.z};
    }
}


export abstract class OrientationGoal {
    abstract getError(current: Frame): Vector3D;
    abstract getErrorGradient(current: Frame): Vector3D;
}

export class anyOrientationGoal extends OrientationGoal {
    constructor(private targetFrame: Frame) {
        super();
    }
    getError(current: Frame): Vector3D {
        return {x: 0, y: 0, z: 0};
    }
    getErrorGradient(current: Frame): Vector3D {
        return {x: 0, y: 0, z: 0};
    }
}

export class ExactOrientationGoal extends OrientationGoal {
    constructor(private targetFrame: Frame) {
        super();
    }
    getError(current: Frame): Vector3D {
        const currentTransform = current.static_translate(0,0,0).getTransformTo();
        const targetTransform = this.targetFrame.static_translate(0,0,0).getTransformTo();
        const R_current = currentTransform.rotationMatrix;
        const R_target = targetTransform.rotationMatrix;
      
        // Quaternion approximation for rotation difference
        const q_current = Matrix.quaternion(R_current);
        const q_target = Matrix.quaternion(R_target);
      
        const q_difference = Quaternion.difference(q_target, q_current);

        return {x: q_difference.x, y: q_difference.y, z: q_difference.z};
    }
    getErrorGradient(current: Frame): Vector3D {
        return {x: 1, y: 1, z: 1};
    }
}