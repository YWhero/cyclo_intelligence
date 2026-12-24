import { useState } from "react";
import MappingTeleopPanel from "../../../mapWorkspace/components/MappingTeleopPanel";
import HeadTeleopPanel from "./HeadTeleopPanel";
import LiftTeleopPanel from "./LiftTeleopPanel";
import ArmTeleopPanel from "./ArmTeleopPanel";

const MODES = ["Mobile", "Head", "Lift", "Arm"];

export default function MappingTeleopSwitcher({ disabled, onPublish, onMessage }) {
  const [selected, setSelected] = useState(0);
  const [moving, setMoving] = useState(false);
  const selectWithKeyboard = (event, index) => {
    if (moving) return;
    let next;
    if (event.key === "ArrowRight") next = (index + 1) % MODES.length;
    else if (event.key === "ArrowLeft") next = (index + MODES.length - 1) % MODES.length;
    else if (event.key === "ArrowDown" || event.key === "ArrowUp") next = (index + 2) % MODES.length;
    else if (event.key === "Home") next = 0;
    else if (event.key === "End") next = MODES.length - 1;
    else return;
    event.preventDefault();
    setSelected(next);
    event.currentTarget.parentElement.querySelectorAll('[role="radio"]')[next].focus();
  };

  return (
    <section aria-label="Mapping teleoperation" className="grid gap-2 min-w-0">
      <div role="radiogroup" aria-label="Teleoperation mode"
        className="grid grid-cols-2 gap-2 p-2 rounded-xl border"
        style={{ borderColor: "var(--mc-border-strong)", background: "var(--mc-surface-2)" }}>
        {MODES.map((mode, index) => (
          <button key={mode} type="button" role="radio" aria-checked={selected === index}
            tabIndex={selected === index ? 0 : -1} disabled={moving}
            className="rounded-lg h-10 min-w-20 px-4 text-xs font-semibold border focus-visible:outline focus-visible:outline-2 disabled:opacity-60"
            style={{ color: selected === index ? "var(--mc-text)" : "var(--mc-text-muted)",
              backgroundColor: selected === index ? "var(--mc-accent-soft)" : "var(--mc-surface)",
              borderColor: selected === index ? "var(--mc-border-strong)" : "var(--mc-border)" }}
            onClick={() => setSelected(index)} onKeyDown={(event) => selectWithKeyboard(event, index)}>
            {mode}
          </button>
        ))}
      </div>
      {/* Unmounting the old panel stops its commands and releases its Activate state. */}
      {selected === 0 && <MappingTeleopPanel disabled={disabled} onPublish={onPublish} onMessage={onMessage} onMovingChange={setMoving} />}
      {selected === 1 && <HeadTeleopPanel disabled={disabled} onMovingChange={setMoving} />}
      {selected === 2 && <LiftTeleopPanel disabled={disabled} onMovingChange={setMoving} />}
      {selected === 3 && <ArmTeleopPanel disabled={disabled} onMovingChange={setMoving} />}
    </section>
  );
}
