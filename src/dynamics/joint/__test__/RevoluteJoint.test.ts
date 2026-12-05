import { describe, it, expect } from "vitest";

import { Vec2 } from "../../../common/Vec2";
import { BoxShape } from "../../../collision/shape/BoxShape";
import { World } from "../../World";
import { Serializer } from "../../../serializer";

import { RevoluteJoint, RevoluteJointDef } from "../RevoluteJoint";

/**
 * A sign pinned to a static pivot. The pivot is a static body at the origin,
 * the sign is a dynamic box (half length 0.5, half thickness 0.1, density 1,
 * so mass 0.2 and inertia 0.01733333333333333) whose near end is pinned to
 * the pivot by a revolute joint; its center starts 0.5 away from the pivot at
 * angle 1.2. There is no gravity. The return spring on the joint pulls the
 * joint angle back to the rest angle:
 * torque = springStiffness * (restAngle - angle) - springDamping * speed.
 */
function createSignOnPivot(spring: Partial<RevoluteJointDef>) {
  const world = new World({ gravity: new Vec2(0, 0) });

  const pivot = world.createBody({ position: new Vec2(0, 0) });

  const sign = world.createBody({
    type: "dynamic",
    position: new Vec2(0.5 * Math.cos(1.2), 0.5 * Math.sin(1.2)),
    angle: 1.2,
  });
  sign.createFixture(new BoxShape(0.5, 0.1), 1);

  const joint = world.createJoint(
    new RevoluteJoint({
      bodyA: pivot,
      bodyB: sign,
      localAnchorA: new Vec2(0, 0),
      localAnchorB: new Vec2(-0.5, 0),
      referenceAngle: 0,
      ...spring,
    }),
  );

  return { world, pivot, sign, joint };
}

describe("RevoluteJoint", function (): void {
  it("swings back to the rest angle", function (): void {
    const { world, sign, joint } = createSignOnPivot({
      springStiffness: 1.2,
      springDamping: 0.08,
      restAngle: 0,
    });

    expect(joint.getSpringStiffness()).to.equal(1.2);
    expect(joint.getSpringDamping()).to.equal(0.08);
    expect(joint.getRestAngle()).to.equal(0);

    const h = 1 / 60;
    const checkpoints: Record<number, [number, number, number, number]> = {
      1: [1.194059457833349, -0.3564356435643565, 0.183944072805444, 0.46493502565385],
      30: [-0.3502493302075424, -3.225515631636645, 0.4696435947812906, -0.1715660055209276],
      60: [-0.3770247017613199, 2.377218072088494, 0.4648820613127708, -0.1840778887558744],
      120: [-0.1449879913930106, -1.274100721493386, 0.4947538204783143, -0.07224027355648839],
    };

    for (let n = 1; n <= 120; n++) {
      world.step(h);
      const checkpoint = checkpoints[n];
      if (checkpoint) {
        const position = sign.getPosition();
        expect(sign.getAngle(), `angle at step ${n}`).closeTo(checkpoint[0], 1e-13);
        expect(sign.getAngularVelocity(), `angular velocity at step ${n}`).closeTo(checkpoint[1], 1e-13);
        expect(position.x, `center x at step ${n}`).closeTo(checkpoint[2], 1e-13);
        expect(position.y, `center y at step ${n}`).closeTo(checkpoint[3], 1e-13);
      }
    }
  });

  it("swings back to a non-zero rest angle", function (): void {
    const { world, sign } = createSignOnPivot({
      springStiffness: 1.2,
      springDamping: 0.08,
      restAngle: 0.5,
    });

    const h = 1 / 60;
    const checkpoints: Record<number, [number, number, number, number]> = {
      60: [0.2774793244814239, 1.419185020924012, 0.4808744936590821, 0.1369661321305503],
      120: [0.4115753749285196, -0.761608365205074, 0.4582458629385332, 0.2000268209510492],
    };

    for (let n = 1; n <= 120; n++) {
      world.step(h);
      const checkpoint = checkpoints[n];
      if (checkpoint) {
        const position = sign.getPosition();
        expect(sign.getAngle(), `angle at step ${n}`).closeTo(checkpoint[0], 1e-13);
        expect(sign.getAngularVelocity(), `angular velocity at step ${n}`).closeTo(checkpoint[1], 1e-13);
        expect(position.x, `center x at step ${n}`).closeTo(checkpoint[2], 1e-13);
        expect(position.y, `center y at step ${n}`).closeTo(checkpoint[3], 1e-13);
      }
    }
  });

  it("stays at the initial angle when the spring stiffness is zero", function (): void {
    const { world, sign } = createSignOnPivot({
      springStiffness: 0,
      springDamping: 0.08,
      restAngle: 0,
    });

    for (let n = 1; n <= 60; n++) {
      world.step(1 / 60);
    }

    expect(sign.getAngle()).to.equal(1.2);
    expect(sign.getAngularVelocity()).to.equal(0);
    expect(sign.getPosition().x).to.equal(0.5 * Math.cos(1.2));
    expect(sign.getPosition().y).to.equal(0.5 * Math.sin(1.2));
  });

  it("keeps the same stiffness and damping with a different time step", function (): void {
    const { world, sign } = createSignOnPivot({
      springStiffness: 1.2,
      springDamping: 0.08,
      restAngle: 0,
    });

    const h = 1 / 30;
    const checkpoints: Record<number, [number, number, number, number]> = {
      1: [1.176240944722922, -0.7128712871287129, 0.192198884984221, 0.4615837828754162],
      30: [-0.3378502126451874, 2.327288398864209, 0.4717347095460361, -0.1657298016170062],
      60: [-0.1572899772412125, -1.188592523984877, 0.4938277068616644, -0.07832110823383366],
    };

    for (let n = 1; n <= 60; n++) {
      world.step(h);
      const checkpoint = checkpoints[n];
      if (checkpoint) {
        const position = sign.getPosition();
        expect(sign.getAngle(), `angle at step ${n}`).closeTo(checkpoint[0], 1e-13);
        expect(sign.getAngularVelocity(), `angular velocity at step ${n}`).closeTo(checkpoint[1], 1e-13);
        expect(position.x, `center x at step ${n}`).closeTo(checkpoint[2], 1e-13);
        expect(position.y, `center y at step ${n}`).closeTo(checkpoint[3], 1e-13);
      }
    }
  });

  it("keeps swinging back after being saved and restored", function (): void {
    const { world, pivot, sign } = createSignOnPivot({
      springStiffness: 1.2,
      springDamping: 0.08,
      restAngle: 0,
    });

    for (let n = 1; n <= 30; n++) {
      world.step(1 / 60);
    }

    expect(pivot.getUserData()).to.equal(null);
    expect(sign.getUserData()).to.equal(null);

    const json = Serializer.toJson(world);
    const restoredWorld = Serializer.fromJson(json);

    let restoredPivot: typeof pivot | null = null;
    let restoredSign: typeof sign | null = null;
    for (let body = restoredWorld.getBodyList(); body; body = body.getNext()) {
      if (body.isDynamic()) {
        restoredSign = body;
      } else {
        restoredPivot = body;
      }
    }

    let restoredJoint: RevoluteJoint | null = null;
    for (let joint = restoredWorld.getJointList(); joint; joint = joint.getNext()) {
      restoredJoint = joint as RevoluteJoint;
    }

    expect(restoredPivot).to.not.equal(null);
    expect(restoredSign).to.not.equal(null);
    expect(restoredJoint).to.not.equal(null);

    // the spring is restored with the work order
    expect(restoredJoint!.getSpringStiffness()).to.equal(1.2);
    expect(restoredJoint!.getSpringDamping()).to.equal(0.08);
    expect(restoredJoint!.getRestAngle()).to.equal(0);

    // nothing extra is attached to the pivot or the sign
    expect(restoredPivot!.getUserData()).to.equal(null);
    expect(restoredSign!.getUserData()).to.equal(null);

    expect(restoredSign!.getMass()).to.equal(0.2);
    expect(restoredSign!.getInertia()).closeTo(0.01733333333333333, 1e-16);

    for (let n = 31; n <= 60; n++) {
      restoredWorld.step(1 / 60);
    }

    expect(restoredSign!.getAngle()).closeTo(-0.3770247017613199, 1e-13);
    expect(restoredSign!.getAngularVelocity()).closeTo(2.377218072088494, 1e-13);
  });
});
