"""Closed-Loop Agentic Manipulation Pipeline for DragonBot V0.3.

Exposes:
  - `AgenticGraspPolicy` (5-Gate Closed-Loop Orchestrator implementing `GraspPolicy`)
  - `PerceptionAgent` & `GateSituation` (Context-efficient <=300-token multimodal analyzer)
  - Time-bounded atomic skills (`AimHeadCamSkill`, `LookAndScanSkill`, `MovePregraspSkill`,
    `MicroNudgeSkill`, `DescendContactWatchSkill`, `AdmittanceCloseSkill`,
    `TestLiftCheckSkill`, `LiftHoldPlaceSkill`, `RecoverLocalSkill`, `SkillResult`)
"""

from manipulation.agentic.gemini_grounder import (
    DEFAULT_GEMINI_MODEL,
    GeminiCallRecord,
    GeminiExecutorGrounder,
    make_antigravity_sdk_transport,
    make_file_bridge_transport,
)
from manipulation.agentic.perception_agent import (
    GateSituation,
    InHandShoePose,
    PerceptionAgent,
    ShelfPartnerTarget,
    VLMGrounderProtocol,
)
from manipulation.agentic.skills import (
    AdmittanceCloseSkill,
    AimHeadCamSkill,
    AtomicSkill,
    DescendContactWatchSkill,
    LiftHoldPlaceSkill,
    LookAndScanSkill,
    MicroNudgeSkill,
    MovePregraspSkill,
    PlaceOnShelfSkill,
    RecoverLocalSkill,
    SkillResult,
    TestLiftCheckSkill,
)
from manipulation.agentic.orchestrator import AgenticGraspPolicy

__all__ = [
    "AgenticGraspPolicy",
    "DEFAULT_GEMINI_MODEL",
    "GeminiCallRecord",
    "GeminiExecutorGrounder",
    "PerceptionAgent",
    "GateSituation",
    "InHandShoePose",
    "ShelfPartnerTarget",
    "VLMGrounderProtocol",
    "AtomicSkill",
    "SkillResult",
    "AimHeadCamSkill",
    "LookAndScanSkill",
    "MovePregraspSkill",
    "MicroNudgeSkill",
    "DescendContactWatchSkill",
    "AdmittanceCloseSkill",
    "TestLiftCheckSkill",
    "LiftHoldPlaceSkill",
    "PlaceOnShelfSkill",
    "RecoverLocalSkill",
]
