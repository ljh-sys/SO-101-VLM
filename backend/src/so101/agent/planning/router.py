"""简单/复杂指令的确定性 Fast-Path 分流器。

- 常规单次抓取（“把小球拿起来”）、常规单次抓放（“把小球放到杯子里”）、安全归位：
  严格返回 False，走原 Fast-Path，零额外 LLM 调用、零延迟影响。
- 非常规空间动作（盖/罩/扣/叠/推/移开障碍/翻转）或多阶段顺序指令（先…再…、依次、多个物体）：
  返回 True，进入高层拆解器。
"""
from __future__ import annotations

import re

_COMPLEX_VERB_RE = re.compile(
    r"盖|罩|倒扣|扣到|扣在|扣住|叠|堆|摞|码放|推开|拨开|挪开|移开|让开|翻转|翻过来|倒立|立起|竖起|套在|套到|"
    r"cover|stack|flip|invert|push\s+aside|move\s+aside",
    re.IGNORECASE,
)
_SEQUENTIAL_RE = re.compile(
    r"先.{1,20}再|然后|接着|依次|分别|全部|所有|逐个|一个个|两个|三个|多个|之后再|再把|并把|"
    r"first\b.{1,30}\bthen\b|after\s+that|and\s+then|one\s+by\s+one",
    re.IGNORECASE,
)
_CLAUSE_SEP_RE = re.compile(r"[，,、；;]")


def is_complex_instruction(instruction: str) -> bool:
    """判断指令是否需要高层任务拆解；常规简单任务严格返回 False。"""
    text = (instruction or "").strip()
    if not text:
        return False
    if _COMPLEX_VERB_RE.search(text):
        return True
    if _SEQUENTIAL_RE.search(text):
        return True
    if len(text) >= 26 and len(_CLAUSE_SEP_RE.findall(text)) >= 2:
        return True
    return False
