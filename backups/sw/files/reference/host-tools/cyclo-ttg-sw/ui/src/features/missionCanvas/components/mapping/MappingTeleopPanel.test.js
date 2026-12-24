import { act, fireEvent, render, screen } from "@testing-library/react";
import MappingTeleopPanel, { TELEOP_TOPIC } from "../../../mapWorkspace/components/MappingTeleopPanel";

const mockPublishActive = jest.fn().mockResolvedValue();
let mockModel = false;
let mockBringdown = false;
jest.mock("../../../../hooks/useNavigationRosTopic", () => ({
  useNavigationRosPublisher: () => mockPublishActive,
  useNavigationRosTopic: (topic) => ({
    topicData: { available: true, data: { data: topic.includes("model_active") ? mockModel : mockBringdown } },
  }),
}));

beforeEach(() => mockPublishActive.mockResolvedValue(undefined));

afterEach(() => { jest.useRealTimers(); mockModel = false; mockBringdown = false; });

test("uses the existing mobile topic without a leader and stops on release", () => {
  jest.useFakeTimers();
  const publish = jest.fn().mockResolvedValue();
  render(<MappingTeleopPanel onPublish={publish} onMessage={jest.fn()} />);
  expect(TELEOP_TOPIC).toBe("/cmd_vel");
  expect(screen.getByRole("button", { name: "Activate" })).toBeEnabled();
  fireEvent.click(screen.getByRole("button", { name: "Activate" }));
  fireEvent.keyDown(window, { key: "w" });
  act(() => jest.advanceTimersByTime(450));
  expect(publish).toHaveBeenCalledTimes(3);
  expect(publish).toHaveBeenNthCalledWith(1, { linearX: 0.4, angularZ: 0 });
  fireEvent.keyUp(window, { key: "w" });
  expect(publish).toHaveBeenLastCalledWith({ linearX: 0, angularZ: 0 });
  const count = publish.mock.calls.length;
  act(() => jest.advanceTimersByTime(450));
  expect(publish).toHaveBeenCalledTimes(count);
});

test.each(["model", "bringdown"])("%s turns Activate off without automatic resume", (owner) => {
  jest.useFakeTimers();
  const publish = jest.fn().mockResolvedValue();
  const message = jest.fn();
  const { rerender } = render(<MappingTeleopPanel onPublish={publish} onMessage={message} />);
  fireEvent.click(screen.getByRole("button", { name: "Activate" }));
  fireEvent.keyDown(window, { key: "w" });
  if (owner === "model") mockModel = true; else mockBringdown = true;
  rerender(<MappingTeleopPanel onPublish={publish} onMessage={message} />);
  expect(screen.getByRole("button", { name: "Activate" })).toBeDisabled();
  const count = publish.mock.calls.length;
  act(() => jest.advanceTimersByTime(600));
  expect(publish).toHaveBeenCalledTimes(count);
  mockModel = false; mockBringdown = false;
  rerender(<MappingTeleopPanel onPublish={publish} onMessage={message} />);
  expect(screen.getByRole("button", { name: "Activate" })).toBeEnabled();
  fireEvent.keyDown(window, { key: "w" });
  act(() => jest.advanceTimersByTime(300));
  expect(publish).toHaveBeenCalledTimes(count);
});
