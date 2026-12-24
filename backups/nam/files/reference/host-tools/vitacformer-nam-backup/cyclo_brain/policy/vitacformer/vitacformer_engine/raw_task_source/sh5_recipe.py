"""Task905/943 SH5, raw tactile, task-conditioned H100. New runtime contract."""
ACTION_HORIZON = 100
ARCHITECTURE_VERSION = 'vitacformer_sh5_905943_raw_task_h100_v1'
TRAINING_RECIPE_VERSION = '905943_balanced_tactile_b128_scratch200k_v3'
TEMPORAL_LOSS_END_WEIGHT = 0.5
TACTILE_TRANSITION_STEP = 2000
RUNTIME_PROPOSAL = {'status': 'offline_candidate_only', 'source_fps': 30, 'action_horizon': 100,
    'POLICY_SOURCE_CHUNK_LIMIT': 20, 'powered_execution_authorized': False,
    'requires_new_task_conditioned_raw_tactile_loader': True}
