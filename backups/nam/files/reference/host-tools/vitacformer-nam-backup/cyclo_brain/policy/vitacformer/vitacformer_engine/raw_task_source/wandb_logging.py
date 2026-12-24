"""Stable online W&B identity and scalar logging, without credential serialization."""
import json
import math
from pathlib import Path
import wandb
from sh5_recipe import TRAINING_RECIPE_VERSION


def flatten(values, prefix):
    result = {}
    for key, value in values.items():
        name = f'{prefix}/{key}'
        if isinstance(value, dict):
            result.update(flatten(value, name))
        elif isinstance(value, (int, float, bool)) and math.isfinite(value):
            result[name] = value
    return result


class RunLogger:
    def __init__(self, root, config):
        root = Path(root)
        identity_path = root / 'wandb_identity.json'
        if identity_path.exists():
            identity = json.loads(identity_path.read_text())
        else:
            run_id = wandb.util.generate_id()
            identity = dict(entity='donggunkim-kyung-hee-university',
                            project='vitacformer_water', id=run_id,
                            name=f'SH5_retrain_{TRAINING_RECIPE_VERSION}_{run_id}')
            identity_path.write_text(json.dumps(identity, indent=2) + '\n')
        self.run = wandb.init(**identity, config=config, resume='allow',
                              mode='online', dir=str(root),
                              settings=wandb.Settings(init_timeout=90))
        if self.run is None or self.run.offline:
            raise RuntimeError('Online WandB logging is required for this run')
        self.run.config.update(config, allow_val_change=True)
        self.highwater = int(self.run.summary.get('last_global_step', -1))
        self.run.define_metric('global_step')
        for prefix in ('train', 'validation', 'checkpoint', 'system'):
            self.run.define_metric(f'{prefix}/*', step_metric='global_step')
        self.run.define_metric('validation/selection_score', summary='min')
        self.run.summary['powered_robot_deployment_approved'] = False
        (root / 'wandb_url.txt').write_text(self.run.url + '\n')
        print(f'[wandb] {self.run.url}', flush=True)

    def log(self, record, prefix=None):
        step = int(record['step'])
        # A restart can replay work newer than latest.pt; do not regress the chart.
        if step <= self.highwater:
            return
        prefix = prefix or record['record_type']
        self.run.log({'global_step': step, **flatten(record, prefix)})
        self.highwater = max(self.highwater, step)
        self.run.summary['last_global_step'] = self.highwater

    def finish(self, failed=False):
        self.run.finish(exit_code=int(failed))
