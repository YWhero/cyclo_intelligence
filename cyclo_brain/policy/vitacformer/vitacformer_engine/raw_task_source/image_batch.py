"""Batch GPU version of the existing per-image photometric distribution."""
import torch
from torch.nn import functional as F

@torch.no_grad()
def prepare_images(image,augment):
    assert image.dtype==torch.uint8 and image.ndim==4
    x=image.float().div_(255.)
    if augment:
        n=len(x);dev=x.device
        def choose(prob):return torch.where(torch.rand(n,device=dev)<prob)[0]
        def uniform(n,low,high):return torch.empty(n,1,1,1,device=dev).uniform_(low,high)
        ids=choose(.8)
        if len(ids):
            a=x[ids];a.mul_(uniform(len(ids),.8,1.2))
            mean=a.mean((-2,-1),keepdim=True)
            a.sub_(mean).mul_(uniform(len(ids),.8,1.2)).add_(mean)
            gray=.2989*a[:,0:1]+.5870*a[:,1:2]+.1140*a[:,2:3]
            a.sub_(gray).mul_(uniform(len(ids),.8,1.2)).add_(gray)
            x[ids]=a;del a
        ids=choose(.3)
        if len(ids):x[ids]=x[ids].clamp(0,1).pow(uniform(len(ids),.85,1.15))
        ids=choose(.15)
        if len(ids):x[ids]=F.avg_pool2d(x[ids],3,stride=1,padding=1)
        ids=choose(.3)
        if len(ids):
            a=x[ids];a.add_(torch.randn_like(a)*uniform(len(ids),.002,.012));x[ids]=a;del a
        x.clamp_(0,1)
    mean=torch.tensor([.485,.456,.406],device=x.device)[None,:,None,None]
    std=torch.tensor([.229,.224,.225],device=x.device)[None,:,None,None]
    return x.sub_(mean).div_(std)
