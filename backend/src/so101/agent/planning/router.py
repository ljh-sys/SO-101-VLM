"""简单/复杂指令的确定性 Fast-Path 分流器。

- 常规单次抓取（“把小球拿起来”）、常规单次抓放（“把小球放到杯子里”）、安全归位：
  严格返回 False，走原 Fast-Path，零额外 LLM 调用、零延迟影响。
- 非常规空间动作（盖/罩/扣/叠/推/移开障碍/翻转/分类/交换）或多目标/多阶段指令（先…再…、依次、分别、
  “把熟番茄放到框里，把生的放到杯子里”、“把笔和胶带放到框里”等）：
  返回 True，进入高层拆解器。
"""
from __future__ import annotations

import re

_COMPLEX_VERB_RE = re.compile(
    r"盖住|盖上|盖到|盖在|盖好|盖起来|(?<![瓶笔杯盒锅碗桶箱罐壶茶水胶顶门井膝马])盖(?![子儿头面])|"
    r"罩|倒扣|扣到|扣在|扣住|叠|堆|摞|码放|推开|拨开|挪开|移开|让开|翻转|翻过来|倒立|立起|竖起|套在|套到|"
    r"分类|分拣|归类|整理|收拾|清空|交换|调换|互换|配对|排序|排列|"
    r"cover|stack|flip|invert|push\s+aside|move\s+aside|sort|organize|swap|exchange",
    re.IGNORECASE,
)
_SEQUENTIAL_RE = re.compile(
    r"先.{1,20}再|然后|接着|依次|分别|全部|所有|逐个|一个个|几个|几件|每个|每件|每颗|每只|这些|那些|多个|"
    r"都放|全放|都拿|全拿|都抓|全抓|保证.{0,12}(?:有|共)|确保.{0,12}(?:有|共)|"
    r"之后再|再把|并把|另外|还有|同时|顺便|以及|"
    r"first\b.{1,30}\bthen\b|after\s+that|and\s+then|one\s+by\s+one|both\b|all\s+the\b",
    re.IGNORECASE,
)
_MULTI_QTY_CN_RE = re.compile(
    r"(?P<before>[^\s，,。；;]{0,4})(?P<num>(?<!\d)(?:[2-9]|[1-9]\d)|[二两三四五六七八九十几])\s*"
    r"(?P<unit>[个件颗枚只支根块瓶盒本袋粒张双对把条份组排堆])(?P<after>[^\s，,。；;]{0,4})"
)
_DEST_PREP_RE = re.compile(r"(?:到|入|进|至|分到|放到|放入|放进|装进|移到)$")
_CONTAINER_NOUN_RE = re.compile(r"^(?:框|筐|盒|盘|碗|杯|桶|篮|槽|区|侧|边|处|位|层|排|列|组|类|种|箱)")
_MULTI_QTY_EN_RE = re.compile(
    r"\b(?:two|three|four|five|six|seven|eight|nine|ten|several|multiple|[2-9])\s+"
    r"(?!boxes?\b|baskets?\b|bins?\b|bowls?\b|cups?\b|trays?\b|plates?\b|containers?\b)[a-z]+",
    re.IGNORECASE,
)
_BA_CLAUSE_RE = re.compile(r"把|将")
_CLAUSE_SEP_RE = re.compile(r"[，,、；;。]")
_CLAUSE_ACTION_RE = re.compile(
    r"放|装|塞|丢|扔|投|摆|移|挪|拿|抓|夹|取|盖|罩|扣|叠|堆|put|place|drop|pick|grab|move",
    re.IGNORECASE,
)
# 单句内出现“把 A 和/与 B 放到/拿起来”等多物体并列（排除“红白/黑白”等无连词颜色修饰）
_MULTI_OBJ_CONJ_RE = re.compile(
    r"(?:把|将|抓|拿|放|移)[^，,；;。]{1,10}(?:和|与|跟)[^，,；;。]{1,10}(?:都|全|一起|放|拿|抓|夹|移|进|到|入)",
)


def _has_multi_object_quantity(text: str) -> bool:
    """检测指令是否包含 >=2 个目标物体（如“四个打印件”“4个零件”“2颗水果”），排除“放到两个框中”等容器修饰。"""
    for m in _MULTI_QTY_CN_RE.finditer(text):
        before = m.group("before") or ""
        after = m.group("after") or ""
        unit = m.group("unit") or ""
        # 排除“放到两个框里/装进2个盒子/两个框中左边那个”这类目的地容器数量描述；
        # 若用户直接操作容器本身（如“把两个盒子拿起来”）则仍按多物体触发拆解。
        has_dest_ctx = bool(_DEST_PREP_RE.search(before)) or bool(re.search(r"[中里内]", after))
        is_container_noun = bool(_CONTAINER_NOUN_RE.match(after)) or (
            unit in ("盒", "袋", "瓶") and bool(_DEST_PREP_RE.search(before))
        )
        if is_container_noun and has_dest_ctx:
            continue
        return True
    return bool(_MULTI_QTY_EN_RE.search(text))


def is_complex_instruction(instruction: str) -> bool:
    """判断指令是否需要高层任务拆解；常规简单单目标任务严格返回 False。"""
    text = (instruction or "").strip()
    if not text:
        return False
    if _COMPLEX_VERB_RE.search(text):
        return True
    if _SEQUENTIAL_RE.search(text):
        return True
    if _has_multi_object_quantity(text):
        return True
    # 出现 2 次及以上“把/将”（如“把熟番茄放到框里，把生的放到杯子里”）
    if len(_BA_CLAUSE_RE.findall(text)) >= 2:
        return True
    # 多分句中存在 >= 2 个独立动作子句（如“红球放框里，绿球放杯子里”）
    clauses = [c.strip() for c in _CLAUSE_SEP_RE.split(text) if c.strip()]
    if len(clauses) >= 2:
        action_clauses = sum(1 for c in clauses if _CLAUSE_ACTION_RE.search(c))
        if action_clauses >= 2:
            return True
    # 单句并列多物体（如“把笔和胶带放到框里”）
    if _MULTI_OBJ_CONJ_RE.search(text):
        return True
    if len(text) >= 26 and len(_CLAUSE_SEP_RE.findall(text)) >= 2:
        return True
    return False
