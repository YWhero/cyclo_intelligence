import { configureStore } from '@reduxjs/toolkit';
import { act, fireEvent, render, screen, waitFor } from '@testing-library/react';
import { Provider } from 'react-redux';
import toast from 'react-hot-toast';
import InferenceControlPanel from './InferenceControlPanel';
import taskReducer, { setInferenceStatus } from '../features/tasks/taskSlice';
import rosReducer from '../features/ros/rosSlice';
import { InferencePhase } from '../constants/taskPhases';
import useCycleHome from '../hooks/useCycleHome';
import { useRosServiceCaller } from '../hooks/useRosServiceCaller';

jest.mock('react-hot-toast', () => {
  const toast = jest.fn();
  toast.error = jest.fn();
  toast.success = jest.fn();
  toast.dismiss = jest.fn();
  return {
    __esModule: true,
    default: toast,
    useToasterStore: () => ({ toasts: [] }),
  };
});

jest.mock('../hooks/useRosServiceCaller', () => ({
  useRosServiceCaller: jest.fn(),
}));

jest.mock('../hooks/useCycleHome', () => ({ __esModule: true, default: jest.fn(() => ({
  status: { status: 'idle', supported_robots: ['ffw_sh5_rev1'] }, error: '', busy: false, start: jest.fn(), cancel: jest.fn(),
})) }));

jest.mock('../hooks/usePolicyBackendStatus', () => ({
  __esModule: true,
  default: () => ({
    readiness: {
      ready: true,
      state: 'ready',
      message: 'Backend ready',
    },
    refreshStatus: jest.fn(),
  }),
  getPolicyBackendReadiness: (status) => status,
}));

const renderPanel = ({
  inferenceMode = 'robot',
  inferencePhase = InferencePhase.READY,
  taskOverrides = {},
  sendRecordCommand: sendOverride = null,
  manualControlBusy = false,
  robotType = 'ffw_sh5_rev1',
} = {}) => {
  const sendRecordCommand = sendOverride || jest.fn().mockResolvedValue({
    success: true,
    message: 'ok',
  });
  useRosServiceCaller.mockReturnValue({ sendRecordCommand });

  const initialTasks = taskReducer(undefined, { type: '@@INIT' });
  const initialRos = rosReducer(undefined, { type: '@@INIT' });
  const { taskInstruction, ...inferenceOverrides } = taskOverrides;
  const sharedTaskInstruction =
    taskInstruction ?? initialTasks.sharedTaskInfo.taskInstruction;
  const store = configureStore({
    reducer: {
      tasks: taskReducer,
      ros: rosReducer,
    },
    preloadedState: {
      tasks: {
        ...initialTasks,
        robotType,
        sharedTaskInfo: {
          ...initialTasks.sharedTaskInfo,
          taskInstruction: sharedTaskInstruction,
        },
        inferenceTaskInfo: {
          ...initialTasks.inferenceTaskInfo,
          policyPath: '/policy_checkpoints/lerobot/model',
          inferenceMode,
          ...inferenceOverrides,
        },
        taskInfo: {
          ...initialTasks.taskInfo,
          policyPath: '/policy_checkpoints/lerobot/model',
          inferenceMode,
          ...taskOverrides,
        },
        inferenceStatus: {
          ...initialTasks.inferenceStatus,
          inferencePhase,
        },
      },
      ros: {
        ...initialRos,
        rosHost: 'localhost',
      },
    },
  });

  const result = render(
    <Provider store={store}>
      <InferenceControlPanel manualControlBusy={manualControlBusy} />
    </Provider>
  );

  return { store, sendRecordCommand, rerenderWithBusy: (busy) => result.rerender(
    <Provider store={store}><InferenceControlPanel manualControlBusy={busy} /></Provider>
  ) };
};

beforeEach(() => {
  useCycleHome.mockReturnValue({ status: { status: 'idle', supported_robots: ['ffw_sh5_rev1'] },
    error: '', busy: false, start: jest.fn(), cancel: jest.fn() });
});

describe('InferenceControlPanel deploy safety', () => {
  beforeEach(() => {
    jest.clearAllMocks();
  });

  test('blocks TargetConditioned ACT until a matching live product mask is ready', async () => {
    const savedFetch = global.fetch;
    global.fetch = jest.fn().mockResolvedValue({ ok: true, text: async () => JSON.stringify({
      available: true, camera_ready: true, state: 'idle', published_frames: 0,
    }) });
    try {
      const { sendRecordCommand } = renderPanel({
        inferenceMode: 'simulation',
        taskOverrides: { policyPath: '/workspace/model/lerobot/Dongkkka/Task000905-RightHand-TargetConditioned-ACT-50k' },
      });
      fireEvent.click(screen.getByRole('button', { name: /start inference/i }));
      await waitFor(() => expect(toast.error).toHaveBeenCalledWith(
        '제품을 선택하고 실시간 마스크 추적이 준비된 뒤 시작하세요.'));
      expect(sendRecordCommand).not.toHaveBeenCalled();
    } finally { global.fetch = savedFetch; }
  });

  test('shows a warning instead of starting immediately for Real Robot Deploy', async () => {
    const { sendRecordCommand } = renderPanel({ inferenceMode: 'robot' });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));

    expect(await screen.findByRole('dialog', { name: /real robot deploy/i }))
      .toBeInTheDocument();
    expect(sendRecordCommand).not.toHaveBeenCalled();
  });

  test('manual gripper movement blocks the Start button and its global keyboard shortcut', () => {
    const { sendRecordCommand } = renderPanel({ inferenceMode: 'simulation', manualControlBusy: true });
    expect(screen.getByRole('button', { name: /Wait for gripper movement/i })).toBeDisabled();
    fireEvent.keyDown(window, { key: ' ', code: 'Space' });
    fireEvent.keyUp(window, { key: ' ', code: 'Space' });
    expect(sendRecordCommand).not.toHaveBeenCalled();
  });

  test('gripper movement beginning during an asynchronous Start check blocks the eventual request', async () => {
    const { sendRecordCommand, rerenderWithBusy } = renderPanel({ inferenceMode: 'simulation' });
    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));
    rerenderWithBusy(true);
    await waitFor(() => expect(toast.error).toHaveBeenCalledWith(expect.stringMatching(/gripper to finish/)));
    expect(sendRecordCommand).not.toHaveBeenCalled();
  });

  test('starts robot deploy only after explicit confirmation', async () => {
    const { sendRecordCommand } = renderPanel({ inferenceMode: 'robot' });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));
    fireEvent.click(await screen.findByRole('button', { name: /^Real Robot Deploy$/i }));

    await waitFor(() => {
      expect(sendRecordCommand).toHaveBeenCalledWith('start_inference', {
        inferenceMode: 'robot',
      });
    });
  });

  test('shows the configured initial pose sync duration in the robot warning', async () => {
    renderPanel({
      inferenceMode: 'robot',
      taskOverrides: {
        initialPoseSync: true,
        initialPoseSyncDurationS: 7.5,
      },
    });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));

    expect(await screen.findByText('Initial Pose Sync: 7.5 s')).toBeInTheDocument();
  });

  test('shows unusual Dataset FPS in the robot confirmation without blocking deploy', async () => {
    const { sendRecordCommand } = renderPanel({
      inferenceMode: 'robot',
      taskOverrides: { inferenceHz: 1515, controlHz: 200 },
    });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));

    expect(await screen.findByText(
      'Dataset FPS is unusually high (1515). Confirm it matches the training dataset.'
    )).toBeInTheDocument();
    expect(screen.getByText(
      'Dataset FPS is higher than Control Hz, so action waypoints will be downsampled.'
    )).toBeInTheDocument();
    expect(sendRecordCommand).not.toHaveBeenCalled();
  });

  test('does not start while Dataset FPS is blank', async () => {
    const { sendRecordCommand } = renderPanel({
      inferenceMode: 'robot',
      taskOverrides: { inferenceHz: '' },
    });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));

    await waitFor(() => {
      expect(toast.error).toHaveBeenCalledWith('Missing required fields: Dataset FPS');
    });
    expect(screen.queryByRole('dialog', { name: /real robot deploy/i }))
      .not.toBeInTheDocument();
    expect(sendRecordCommand).not.toHaveBeenCalled();
  });

  test('resumes a regular robot session without another deploy warning', async () => {
    const { store, sendRecordCommand } = renderPanel({
      inferenceMode: 'robot',
      taskOverrides: {
        initialPoseSync: true,
        initialPoseSyncDurationS: 10.0,
      },
    });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));
    fireEvent.click(await screen.findByRole('button', { name: /^Real Robot Deploy$/i }));
    await waitFor(() => {
      expect(sendRecordCommand).toHaveBeenCalledWith('start_inference', {
        inferenceMode: 'robot',
      });
    });

    act(() => {
      store.dispatch(setInferenceStatus({ inferencePhase: InferencePhase.INFERENCING }));
    });
    act(() => {
      store.dispatch(setInferenceStatus({ inferencePhase: InferencePhase.PAUSED }));
    });
    sendRecordCommand.mockClear();

    fireEvent.click(screen.getByRole('button', { name: /resume inference/i }));

    await waitFor(() => {
      expect(sendRecordCommand).toHaveBeenCalledWith('resume_inference', {
        inferenceMode: 'robot',
      });
    });
    expect(screen.queryByRole('dialog', { name: /real robot deploy/i }))
      .not.toBeInTheDocument();
  });

  test('resumes an interrupted sync without another deploy warning', async () => {
    const { store, sendRecordCommand } = renderPanel({
      inferenceMode: 'robot',
      taskOverrides: {
        initialPoseSync: true,
        initialPoseSyncDurationS: 10.0,
      },
    });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));
    fireEvent.click(await screen.findByRole('button', { name: /^Real Robot Deploy$/i }));
    await waitFor(() => {
      expect(sendRecordCommand).toHaveBeenCalledWith('start_inference', {
        inferenceMode: 'robot',
      });
    });

    act(() => {
      store.dispatch(setInferenceStatus({ inferencePhase: InferencePhase.SYNCING }));
    });
    act(() => {
      store.dispatch(setInferenceStatus({ inferencePhase: InferencePhase.PAUSED }));
    });
    sendRecordCommand.mockClear();

    fireEvent.click(screen.getByRole('button', { name: /resume inference/i }));

    await waitFor(() => {
      expect(sendRecordCommand).toHaveBeenCalledWith('resume_inference', {
        inferenceMode: 'robot',
      });
    });
    expect(screen.queryByRole('dialog', { name: /real robot deploy/i }))
      .not.toBeInTheDocument();
  });

  test('rejects an invalid initial pose sync duration before robot confirmation', async () => {
    const { sendRecordCommand } = renderPanel({
      inferenceMode: 'robot',
      taskOverrides: {
        initialPoseSync: true,
        initialPoseSyncDurationS: 0.5,
      },
    });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));

    await waitFor(() => {
      expect(toast.error).toHaveBeenCalledWith(
        'Initial Pose Sync duration must be between 1 and 60 seconds'
      );
    });
    expect(screen.queryByRole('dialog', { name: /real robot deploy/i }))
      .not.toBeInTheDocument();
    expect(sendRecordCommand).not.toHaveBeenCalled();
  });

  test('keeps Stop and Clear enabled while initial pose sync is active', () => {
    renderPanel({
      inferenceMode: 'robot',
      inferencePhase: InferencePhase.SYNCING,
    });

    expect(screen.getByRole('button', { name: /start inference/i })).toBeDisabled();
    expect(screen.getByRole('button', { name: /pause inference/i })).toBeEnabled();
    expect(screen.getByRole('button', { name: /unload model/i })).toBeEnabled();
    expect(screen.getByText('Synchronizing initial robot pose...')).toBeInTheDocument();
  });

  test.each([
    ['Stop', /pause inference/i, 'stop_inference'],
    ['Clear', /unload model/i, 'finish'],
  ])('keeps SYNCING after a failed %s hold', async (
    _label,
    buttonName,
    command,
  ) => {
    const sendRecordCommand = jest.fn().mockResolvedValue({
      success: false,
      message: 'current-pose hold failed; retry',
    });
    const { store } = renderPanel({
      inferenceMode: 'robot',
      inferencePhase: InferencePhase.SYNCING,
      sendRecordCommand,
    });

    fireEvent.click(screen.getByRole('button', { name: buttonName }));

    await waitFor(() => {
      expect(sendRecordCommand).toHaveBeenCalledWith(command, {});
      expect(toast.error).toHaveBeenCalledWith(
        'Command failed: current-pose hold failed; retry'
      );
    });
    expect(store.getState().tasks.inferenceStatus.inferencePhase)
      .toBe(InferencePhase.SYNCING);
    expect(screen.getByRole('button', { name: /pause inference/i })).toBeEnabled();
    expect(screen.getByRole('button', { name: /unload model/i })).toBeEnabled();
  });

  test('can switch the pending start to 3D Sim Deploy from the warning', async () => {
    const { store, sendRecordCommand } = renderPanel({ inferenceMode: 'robot' });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));
    fireEvent.click(await screen.findByRole('button', { name: /^3D Sim Deploy$/i }));

    await waitFor(() => {
      expect(store.getState().tasks.taskInfo.inferenceMode).toBe('simulation');
      expect(sendRecordCommand).toHaveBeenCalledWith('start_inference', {
        inferenceMode: 'simulation',
      });
    });
  });

  test('keeps loading state when start command times out after LOADING begins', async () => {
    let rejectStart;
    const sendRecordCommand = jest.fn(() => new Promise((_, reject) => {
      rejectStart = reject;
    }));
    const { store } = renderPanel({
      inferenceMode: 'simulation',
      sendRecordCommand,
    });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));

    await waitFor(() => {
      expect(sendRecordCommand).toHaveBeenCalledWith('start_inference', {
        inferenceMode: 'simulation',
      });
    });

    act(() => {
      store.dispatch(setInferenceStatus({ inferencePhase: InferencePhase.LOADING }));
      rejectStart(new Error('Service call timeout for /task/command'));
    });

    await waitFor(() => {
      expect(toast).toHaveBeenCalledWith(
        'Model loading is still running. Large downloads can take several minutes.'
      );
    });
    expect(toast.error).not.toHaveBeenCalledWith(
      expect.stringContaining('Command timeout')
    );
    expect(store.getState().tasks.inferenceStatus.inferencePhase)
      .toBe(InferencePhase.LOADING);
  });

  test('does not expose recording controls on the inference panel', async () => {
    const { sendRecordCommand } = renderPanel({
      inferenceMode: 'simulation',
      inferencePhase: InferencePhase.INFERENCING,
    });

    expect(screen.queryByRole('button', { name: /start recording/i })).not.toBeInTheDocument();
    expect(screen.queryByRole('button', { name: /save recording/i })).not.toBeInTheDocument();
    expect(screen.queryByRole('button', { name: /discard recording/i })).not.toBeInTheDocument();

    fireEvent.keyDown(window, { key: 'r', code: 'KeyR' });
    fireEvent.keyUp(window, { key: 'r', code: 'KeyR' });

    await waitFor(() => {
      expect(sendRecordCommand).not.toHaveBeenCalled();
    });
  });

  test('requires shared task instruction for language-conditioned inference', async () => {
    const { sendRecordCommand } = renderPanel({
      inferenceMode: 'simulation',
      taskOverrides: {
        serviceType: 'groot',
        policyType: 'n17',
        taskInstruction: [],
      },
    });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));

    await waitFor(() => {
      expect(toast.error).toHaveBeenCalledWith('Missing required fields: Task Instruction');
      expect(sendRecordCommand).not.toHaveBeenCalled();
    });
  });

  test('allows language-conditioned inference when shared task instruction is set', async () => {
    const { sendRecordCommand } = renderPanel({
      inferenceMode: 'simulation',
      taskOverrides: {
        serviceType: 'groot',
        policyType: 'n17',
        taskInstruction: ['pick up the red cup'],
      },
    });

    fireEvent.click(screen.getByRole('button', { name: /start inference/i }));

    await waitFor(() => {
      expect(sendRecordCommand).toHaveBeenCalledWith('start_inference', {
        inferenceMode: 'simulation',
      });
    });
  });
});


describe('Cycle Home', () => {
  beforeEach(() => {
    useCycleHome.mockReturnValue({ status: { status: 'idle', supported_robots: ['ffw_sh5_rev1'] },
      busy: false, error: '', start: jest.fn(), cancel: jest.fn() });
  });
  test.each(['rho', 'groot', 'lerobot', 'vitacformer'])('is available for %s and requests home without starting inference', (serviceType) => {
    const { sendRecordCommand } = renderPanel({ inferencePhase: InferencePhase.INFERENCING, taskOverrides: { serviceType } });
    fireEvent.click(screen.getByRole('button', { name: 'Cycle Home' }));
    expect(useCycleHome().start).toHaveBeenCalledWith('ffw_sh5_rev1');
    expect(sendRecordCommand).not.toHaveBeenCalled();
  });
  test('simulation cannot move the physical robot home', () => {
    renderPanel({ inferenceMode: 'simulation' });
    expect(screen.getByRole('button', { name: 'Cycle Home' })).toBeDisabled();
  });
  test('home remains disabled for robots without a configured pose', () => {
    renderPanel({ robotType: 'f1' });
    expect(screen.getByRole('button', { name: 'Cycle Home' })).toBeDisabled();
  });
  test('homing blocks Start and its keyboard shortcut, and offers cancellation', () => {
    useCycleHome.mockReturnValue({ status: { status: 'running', supported_robots: ['ffw_sh5_rev1'] },
      busy: true, error: '', start: jest.fn(), cancel: jest.fn() });
    const { sendRecordCommand } = renderPanel();
    expect(screen.getByRole('button', { name: /start inference/i })).toBeDisabled();
    fireEvent.keyDown(window, { key: ' ', code: 'Space' });
    fireEvent.keyUp(window, { key: ' ', code: 'Space' });
    expect(sendRecordCommand).not.toHaveBeenCalled();
    fireEvent.click(screen.getByRole('button', { name: 'Cycle Home' }));
    expect(useCycleHome().cancel).toHaveBeenCalledTimes(1);
  });
});
