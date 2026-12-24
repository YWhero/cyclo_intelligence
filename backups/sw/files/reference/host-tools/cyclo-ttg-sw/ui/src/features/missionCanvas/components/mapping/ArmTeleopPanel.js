import { useEffect, useRef, useState } from "react";
import { useSelector } from "react-redux";
import rosConnectionManager from "../../../../utils/rosConnectionManager";
import { ArmTeleopClient, ARM_PRESETS } from "../../lib/armTeleop";
import { ActionButton, Panel } from "../../../mapWorkspace/components/primitives";
import { MISSION_TEXT_MUTED } from "../../../mapWorkspace/lib/theme";

const INITIAL = { active: false, direction: null, reason: "ROS disconnected" };

export default function ArmTeleopPanel({ disabled = false, onMovingChange }) {
  const rosbridgeUrl = useSelector((state) => state.ros.rosbridgeUrl);
  const robotType = useSelector((state) => state.tasks?.robotType || "");
  const supported = /^ffw_sh5(?:_rev1)?$/i.test(robotType);
  const clientRef = useRef(null);
  const [state, setState] = useState(INITIAL);
  useEffect(() => {
    onMovingChange?.(!!state.direction);
  }, [state.direction, onMovingChange]);
  useEffect(() => () => onMovingChange?.(false), [onMovingChange]);

  useEffect(() => {
    const update = () => {
      const ros = rosConnectionManager.url === rosbridgeUrl ? rosConnectionManager.getCurrentConnection?.() : null;
      if (clientRef.current?.ros !== ros) {
        clientRef.current?.dispose();
        clientRef.current = ros && supported ? new ArmTeleopClient(ros) : null;
      }
      if (disabled || document.hidden) clientRef.current?.deactivate();
      clientRef.current?.tick();
      setState(clientRef.current?.snapshot() || INITIAL);
    };
    const interrupt = () => {
      clientRef.current?.deactivate();
      setState(clientRef.current?.snapshot() || INITIAL);
    };
    update();
    const timer = window.setInterval(update, 100);
    window.addEventListener("blur", interrupt);
    document.addEventListener("visibilitychange", interrupt);
    return () => {
      window.clearInterval(timer);
      window.removeEventListener("blur", interrupt);
      document.removeEventListener("visibilitychange", interrupt);
      clientRef.current?.dispose();
      clientRef.current = null;
    };
  }, [disabled, rosbridgeUrl, supported]);

  const reason = !supported ? "Select SH5 to use these arm presets" : disabled ? "Unavailable while another operation is running" : state.reason;
  const act = (method, key) => {
    clientRef.current?.[method](key);
    setState(clientRef.current?.snapshot() || INITIAL);
  };
  return (
    <Panel title="Arm Teleop" className="grid gap-3 content-start">
      <div className="flex items-center justify-between gap-2">
        <span className="text-xs" style={{ color: MISSION_TEXT_MUTED }}>
          {state.direction ? "Moving" : state.active ? "Active" : "Inactive"}
        </span>
        <ActionButton variant="secondary" active={state.active} disabled={!!reason || !!state.direction}
          onClick={() => act(state.active ? "deactivate" : "activate")}>
          {state.active ? "Deactivate arm" : "Activate arm"}
        </ActionButton>
      </div>
      {reason && <p role="status" className="text-xs m-0" style={{ color: MISSION_TEXT_MUTED }}>{reason}</p>}
      <div className="grid grid-cols-3 gap-2">
        {ARM_PRESETS.map((pose) => (
          <ActionButton key={pose.key} variant="secondary" active={state.direction === pose.key}
            disabled={!!reason || !state.active || !!state.direction} onClick={() => act("movePose", pose.key)}>
            <span>{pose.label}<span className="block text-[10px] font-normal mt-1">
              {pose.display_name || (pose.preset_id === 2 ? "Home" : pose.preset_id === 1 ? "Ready" : pose.preset_id === 3 ? "Outward" : "Pedal")}
            </span></span>
          </ActionButton>
        ))}
      </div>
    </Panel>
  );
}
