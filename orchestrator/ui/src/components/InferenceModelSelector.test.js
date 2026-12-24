import { configureStore } from '@reduxjs/toolkit';
import { fireEvent, render, screen } from '@testing-library/react';
import { Provider } from 'react-redux';
import InferenceModelSelector from './InferenceModelSelector';
import taskReducer, { selectInferenceTaskInfo } from '../features/tasks/taskSlice';

test('selects ViTacFormer with its own backend and restores existing policy defaults', () => {
  const store = configureStore({ reducer: { tasks: taskReducer } });
  render(<Provider store={store}><InferenceModelSelector /></Provider>);
  const selector = screen.getByRole('combobox');
  expect(selectInferenceTaskInfo(store.getState())).toMatchObject({
    serviceType: 'lerobot', policyType: 'act', inferenceHz: 15, actionRequestMode: 'async',
  });
  fireEvent.change(selector, { target: { value: 'vitacformer:vitacformer' } });
  expect(selectInferenceTaskInfo(store.getState())).toMatchObject({
    serviceType: 'vitacformer', policyType: 'vitacformer', inferenceHz: 30,
    actionRequestMode: 'async', accelerationMode: 'pytorch',
  });
  fireEvent.change(selector, { target: { value: 'lerobot:act' } });
  expect(selectInferenceTaskInfo(store.getState())).toMatchObject({
    serviceType: 'lerobot', policyType: 'act', inferenceHz: 15, actionRequestMode: 'async',
  });
});

test('RHO uses its Docker backend, checkpoint, task and trained 30 Hz rate', () => {
  const store = configureStore({ reducer: { tasks: taskReducer } });
  render(<Provider store={store}><InferenceModelSelector /></Provider>);
  fireEvent.change(screen.getByRole('combobox'), { target: { value: 'rho:rho' } });
  expect(selectInferenceTaskInfo(store.getState())).toMatchObject({
    serviceType: 'rho', policyType: 'rho', inferenceHz: 30,
    taskInstruction: ['Task905'], accelerationMode: 'pytorch',
    policyPath: '/workspace/model/rho/RHO-SH5-Task905-943-Tactile-25477/checkpoint.pt',
  });
  fireEvent.change(screen.getByRole('combobox'), { target: { value: 'lerobot:act' } });
  expect(selectInferenceTaskInfo(store.getState()).inferenceHz).toBe(15);
});

test('loads the named Task905 tactile preset and clears it when switching to ordinary FastWAM', () => {
  const store = configureStore({ reducer: { tasks: taskReducer } });
  render(<Provider store={store}><InferenceModelSelector /></Provider>);
  const selector = screen.getByRole('combobox');
  fireEvent.change(selector, { target: { value: 'lerobot:sh5_fastwam' } });
  expect(selectInferenceTaskInfo(store.getState())).toMatchObject({
    policyPath: '/workspace/model/lerobot/Dongkkka/fastwam-sh5-right-task905',
    policyType: 'sh5_fastwam', serviceType: 'lerobot', controlHz: 30, inferenceHz: 30,
    actionRequestMode: 'sync', accelerationMode: 'pytorch',
  });
  fireEvent.change(selector, { target: { value: 'lerobot:fastwam' } });
  expect(selectInferenceTaskInfo(store.getState())).toMatchObject({ policyType: 'fastwam', policyPath: '' });
});
