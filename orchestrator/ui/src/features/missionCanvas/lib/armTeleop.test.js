import ROSLIB from "roslib";
import { ArmTeleopClient } from "./armTeleop";

jest.mock("roslib", () => ({
  Topic: jest.fn().mockImplementation((options) => ({
    ...options, subscribe: jest.fn(), unsubscribe: jest.fn(), publish: jest.fn(), unadvertise: jest.fn(),
  })),
  Service: jest.fn().mockImplementation(() => ({ callService: jest.fn() })),
  Message: jest.fn().mockImplementation((data) => data),
  ServiceRequest: jest.fn().mockImplementation((data) => data),
}));

test("permits arm activation outside bounds but still checks preset destinations", () => {
  ROSLIB.Topic.mockImplementation((options) => ({
    ...options, subscribe: jest.fn(), unsubscribe: jest.fn(), publish: jest.fn(), unadvertise: jest.fn(),
  }));
  ROSLIB.Service.mockImplementation(() => ({ callService: jest.fn() }));
  ROSLIB.Message.mockImplementation((data) => data);
  ROSLIB.ServiceRequest.mockImplementation((data) => data);
  const arm = new ArmTeleopClient({ isConnected: true }, () => 0);
  const update = (client, joint2) => {
    client.subscription.subscribe.mock.calls[0][0]({
      name: client.config.joints, position: [0, joint2, 0, -1.57, 0, 0, 0],
    });
  };
  arm.clients.forEach((client, side) => {
    update(client, side === 0 ? 0.1670840636 : 0.0427836829);
    client.tick();
    client.service.callService.mock.calls.at(-1)[1]({
      controller: [{ name: client.config.controller, state: "active" }],
    });
  });
  expect(arm.activate()).toBe(true);
  arm.clients.forEach((client) => expect(client.publisher.publish).not.toHaveBeenCalled());
  update(arm.clients[1], 0.061);
  expect(arm.snapshot().reason).toBe("");
  expect(arm.clients[1].moveTo([0, 0.07, 0, -1.57, 0, 0, 0], 1, "outside")).toBe(false);
  expect(arm.movePose("pose1")).toBe(true);
  arm.dispose();
});


test("left arm activation permits measured positions outside the configured range", () => {
  ROSLIB.Topic.mockImplementation((options) => ({
    ...options, subscribe: jest.fn(), unsubscribe: jest.fn(), publish: jest.fn(), unadvertise: jest.fn(),
  }));
  ROSLIB.Service.mockImplementation(() => ({ callService: jest.fn() }));
  ROSLIB.Message.mockImplementation((data) => data);
  ROSLIB.ServiceRequest.mockImplementation((data) => data);
  const arm = new ArmTeleopClient({ isConnected: true }, () => 0);
  const left = arm.clients[0];
  const update = (joint2) => left.subscription.subscribe.mock.calls[0][0]({
    name: left.config.joints, position: [0, joint2, 0, -1.57, 0, 0, 0],
  });
  update(-0.0427836829); left.tick();
  left.service.callService.mock.calls.at(-1)[1]({
    controller: [{ name: left.config.controller, state: "active" }],
  });
  expect(left.activate()).toBe(true);
  expect(left.publisher.publish).not.toHaveBeenCalled();
  update(-0.061);
  expect(left.blocker()).toBe("");
  expect(left.activate()).toBe(true);
  update(0.1670840636);
  expect(left.activate()).toBe(true);
  arm.dispose();
});
