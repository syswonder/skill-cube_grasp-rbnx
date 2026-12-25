# SPDX-License-Identifier: MulanPSL-2.0
"""Robonix primitive client. Lazy, session-scoped bindings; never auto-retries."""
import math,threading
import grpc
from robonix_api import ATLAS
from robonix_api.atlas_types import LifecycleState, Transport
import camera_pb2,hand_pb2,d1_edu_arm_pb2,robonix_contracts_pb2_grpc as services

ARM='robonix/primitive/beingbeyond/d1_edu/arm';HAND='robonix/primitive/hand';CAM='robonix/primitive/camera'
SPECS={
 'snapshot':('d1_camera',CAM,camera_pb2,'GetCameraImage','RobonixPrimitiveCameraSnapshotStub'),
 'arm_state':('d1_arm',ARM,d1_edu_arm_pb2,'GetJointState','RobonixPrimitiveBeingbeyondD1EduArmGetStateStub'),
 'head_state':('d1_arm',ARM,d1_edu_arm_pb2,'GetHeadState','RobonixPrimitiveBeingbeyondD1EduArmGetHeadStateStub'),
 'set_head':('d1_arm',ARM,d1_edu_arm_pb2,'SetHead','RobonixPrimitiveBeingbeyondD1EduArmSetHeadStub'),
 'arm_move':('d1_arm',ARM,d1_edu_arm_pb2,'MoveJoint','RobonixPrimitiveBeingbeyondD1EduArmMoveJointStub'),
 'hand_state':('d1_hand',HAND,hand_pb2,'GetJointState','RobonixPrimitiveHandGetStateStub'),
 'hand_move':('d1_hand',HAND,hand_pb2,'MoveJoint','RobonixPrimitiveHandMoveJointStub'),
 'hand_speed':('d1_hand',HAND,hand_pb2,'SetJointSpeedLimits','RobonixPrimitiveHandSetJointSpeedLimitsStub'),
 'tactile':('d1_hand',HAND,hand_pb2,'GetTactile','RobonixPrimitiveHandGetTactileStub')}
CAPABILITIES={'snapshot':'snapshot','arm_state':'get_state','head_state':'get_head_state','set_head':'set_head',
 'arm_move':'move_joint','hand_state':'get_state','hand_move':'move_joint','hand_speed':'set_joint_speed_limits','tactile':'get_tactile'}

class RpcAdapter:
 def __init__(self,timeout_s,*,atlas=ATLAS,wire_factory=grpc.insecure_channel,consumer='d1-cube-skill'):
  self.timeout=float(timeout_s)
  if not math.isfinite(self.timeout) or self.timeout<=0:raise ValueError('invalid RPC timeout')
  self.atlas=atlas;self.wire_factory=wire_factory;self.consumer=consumer
  self._connections={};self._lock=threading.RLock()
 def _connect(self,name):
  provider,namespace,module,method,stub_name=SPECS[name];contract=namespace+'/'+CAPABILITIES[name]
  found=self.atlas.find_capability(provider_id=provider,contract_id=contract,transport=Transport.GRPC)
  if len(found)!=1:raise RuntimeError('capability unavailable or ambiguous: '+contract)
  providers=self.atlas.query(id=provider)
  if len(providers)!=1 or providers[0].state!=LifecycleState.ACTIVE:raise RuntimeError('provider not active: '+provider)
  binding_ctx=self.atlas.connect_capability(consumer_id=self.consumer,provider_id=provider,contract_id=contract,transport=Transport.GRPC)
  binding=binding_ctx.__enter__();wire=None
  try:
   endpoint=binding.endpoint.removeprefix('http://')
   if not endpoint or endpoint.startswith('https://'):raise RuntimeError('unsupported endpoint')
   wire=self.wire_factory(endpoint);grpc.channel_ready_future(wire).result(timeout=self.timeout)
   stub=getattr(services,stub_name)(wire)
  except BaseException:
   if wire is not None:wire.close()
   binding_ctx.__exit__(None,None,None);raise
  self._connections[name]=(binding_ctx,wire,stub)
  return stub
 def call(self,name,*,timeout_s=None,**fields):
  if name not in SPECS:raise ValueError('unknown capability')
  timeout=self.timeout if timeout_s is None else float(timeout_s)
  if not math.isfinite(timeout) or timeout<=0:raise ValueError('invalid RPC timeout')
  _,_,module,method,_=SPECS[name]
  request=getattr(module,method+'_Request')(**fields)
  with self._lock:
   if name in self._connections:
    provider=SPECS[name][0]; providers=self.atlas.query(id=provider)
    if len(providers)!=1 or providers[0].state!=LifecycleState.ACTIVE:raise RuntimeError('provider not active: '+provider)
    stub=self._connections[name][2]
   else:stub=self._connect(name)
   # A timeout may mean the command was accepted. Propagate; never retry.
   response=getattr(stub,method)(request,timeout=timeout)
  if hasattr(response,'ok') and not response.ok:raise RuntimeError(name+': '+response.message)
  return response
 def close(self):
  with self._lock:
   connections=list(self._connections.values());self._connections.clear()
   errors=[]
   for ctx,wire,_ in connections:
    try:wire.close()
    except Exception as exc:errors.append(str(exc))
    try:ctx.__exit__(None,None,None)
    except Exception as exc:errors.append(str(exc))
   if errors:raise RuntimeError('binding cleanup failed: '+'; '.join(errors))
