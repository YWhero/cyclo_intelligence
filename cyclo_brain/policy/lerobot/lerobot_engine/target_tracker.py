"""Bounded online use of the pinned official SAM2 video predictor."""

from pathlib import Path
import os
import sys
import tempfile

import numpy as np
from PIL import Image
import torch


ASSETS = Path('/workspace/tc_act_tracker')


class CapturedForward:
    """Replay fixed-shape CUDA work while preserving independent frame outputs."""

    def __init__(self, forward, max_entries=4):
        self.forward = forward
        self.cache = {}
        self.max_entries = max_entries

    @staticmethod
    def map(value, fn):
        if isinstance(value, torch.Tensor):
            return fn(value)
        if isinstance(value, dict):
            return {key: CapturedForward.map(item, fn) for key, item in value.items()}
        if isinstance(value, tuple):
            return tuple(CapturedForward.map(item, fn) for item in value)
        if isinstance(value, list):
            return [CapturedForward.map(item, fn) for item in value]
        return value

    @staticmethod
    def copy(target, source):
        if isinstance(target, torch.Tensor):
            target.copy_(source)
        elif isinstance(target, dict):
            for key, item in target.items():
                CapturedForward.copy(item, source[key])
        elif isinstance(target, (tuple, list)):
            for item, other in zip(target, source):
                CapturedForward.copy(item, other)

    def __call__(self, *args, **kwargs):
        values = (args, kwargs)
        key = repr(self.map(values, lambda tensor: (
            tuple(tensor.shape), str(tensor.dtype), str(tensor.device))))
        if key not in self.cache:
            # Initial point/box prompts and subsequent tracking use a few
            # fixed shapes. Bound storage if an unexpected prompt is added.
            if len(self.cache) >= self.max_entries:
                return self.forward(*args, **kwargs)
            inputs = self.map(values, lambda tensor: tensor.clone())
            stream = torch.cuda.Stream()
            stream.wait_stream(torch.cuda.current_stream())
            with torch.cuda.stream(stream):
                for _ in range(3):
                    self.forward(*inputs[0], **inputs[1])
            torch.cuda.current_stream().wait_stream(stream)
            graph = torch.cuda.CUDAGraph()
            with torch.cuda.graph(graph):
                output = self.forward(*inputs[0], **inputs[1])
            self.cache[key] = inputs, graph, output
        inputs, graph, output = self.cache[key]
        self.copy(inputs, values)
        graph.replay()
        # SAM2 retains conditioning and memory across frames. Those tensors
        # must not alias graph outputs overwritten by the next replay.
        return self.map(output, lambda tensor: tensor.clone())


class StreamingSAM2:
    def __init__(self):
        sys.path[:0] = [str(ASSETS / 'deps'), str(ASSETS / 'vendor')]
        os.environ.setdefault('TQDM_DISABLE', '1')
        from sam2.build_sam import build_sam2_video_predictor
        if not torch.cuda.is_available():
            raise RuntimeError('SAM2 target tracking requires CUDA')
        torch.set_num_threads(3)
        self.model = build_sam2_video_predictor(
            'configs/sam2.1/sam2.1_hiera_t.yaml', str(ASSETS / 'sam2.1_hiera_tiny.pt'),
            hydra_overrides_extra=['++model.image_size=384'], apply_postprocessing=False,
        )
        self.model.to(dtype=torch.bfloat16)
        # Memory attention has a changing number of frames and stays eager.
        for module in (self.model.image_encoder, self.model.memory_encoder,
                       self.model.sam_mask_decoder):
            module.forward = CapturedForward(module.forward)
        self.model.memory_attention.forward = CapturedForward(
            self.model.memory_attention.forward, max_entries=20)
        self.warmed_up = False
        self.state = None
        self.index = 0

    @torch.inference_mode()
    def begin(self, rgb, point=None, box=None):
        # init_state uses the official image normalization and state layout.
        # A lossless PNG in the frame folder preserves the selected RGB pixels.
        with torch.autocast('cuda', dtype=torch.bfloat16), tempfile.TemporaryDirectory() as directory:
            Image.fromarray(rgb).save(Path(directory) / '00000.jpg', format='PNG')
            self.state = self.model.init_state(directory, offload_video_to_cpu=True)
            self.state['images'] = {0: self.state['images'][0]}
            self.index = 0
            kwargs = {'inference_state': self.state, 'frame_idx': 0, 'obj_id': 1}
            if box is not None:
                kwargs['box'] = np.asarray(box, dtype=np.float32)
            else:
                kwargs.update(points=np.asarray([point], dtype=np.float32),
                              labels=np.asarray([1], dtype=np.int32))
            self.model.add_new_points_or_box(**kwargs)
            result = self._result()
            if not self.warmed_up:
                # Memory/object-pointer shapes grow for the first 16 frames.
                # Capture those shapes before publishing a live attempt.
                for _ in range(17):
                    self.track(rgb)
                self.warmed_up = True
                return self.begin(rgb, point=point, box=box)
            return result

    @torch.inference_mode()
    def track(self, rgb):
        if self.state is None:
            raise RuntimeError('Select a product before tracking')
        self.index += 1
        size = self.model.image_size
        pixels = np.asarray(Image.fromarray(rgb).resize((size, size))).copy()
        image = torch.from_numpy(pixels).permute(2, 0, 1).float() / 255.0
        mean = image.new_tensor([.485, .456, .406])[:, None, None]
        std = image.new_tensor([.229, .224, .225])[:, None, None]
        self.state['images'][self.index] = (image - mean) / std
        self.state['num_frames'] = self.index + 1
        with torch.autocast('cuda', dtype=torch.bfloat16):
            result = self._result()
        # Retain the conditioning frame and enough recent memory for all
        # mask-memory and object-pointer attention windows in this model.
        oldest = self.index - max(32, self.model.max_obj_ptrs_in_encoder * 2)
        for key in list(self.state['images']):
            if key not in (0, self.index):
                del self.state['images'][key]
        for outputs in self.state['output_dict_per_obj'].values():
            for key in list(outputs['non_cond_frame_outputs']):
                if key < oldest:
                    del outputs['non_cond_frame_outputs'][key]
        for frames in self.state['frames_tracked_per_obj'].values():
            for key in list(frames):
                if key and key < oldest:
                    del frames[key]
        return result

    def _result(self):
        predictions = self.model.propagate_in_video(
            self.state, start_frame_idx=self.index, max_frame_num_to_track=0,
        )
        _, identities, logits = next(predictions)
        predictions.close()
        if identities != [1]:
            raise RuntimeError('SAM2 changed the selected object identity')
        outputs = self.state['output_dict_per_obj'][0]
        output = (outputs['cond_frame_outputs'].get(self.index)
                  or outputs['non_cond_frame_outputs'][self.index])
        score = float(output['object_score_logits'].sigmoid().item())
        return (logits[0, 0] > 0).cpu().numpy(), score
