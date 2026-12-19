#!/usr/bin/env python3
"""按 .env 中的 API Key 名单统计每个人在 DeepSeek 上花了多少钱。

数据来源分两种模式：

- `--mode cost`（默认）：调用 platform.deepseek.com 的官方按 Key 花费接口
  `GET /api/v0/usage/by_api_key/cost`，把结果映射回 `.env/API_KEY.csv` 中的
  姓名。该接口只认平台**登录态**，不认 API Key，因此需要 `--token` 或环境变量
  `DEEPSEEK_PLATFORM_TOKEN`（浏览器登录 platform.deepseek.com 后，从
  localStorage 的 `userToken` 复制）。
- `--mode balance`：只用 API Key 查询 `GET /user/balance`。同一账号下的所有 Key
  余额相同，只能看到账户余额，不能区分个人消费，仅作连通性/余额核对。

注意：`api.deepseek.com` 只有余额接口，没有任何用量或账单接口，DeepSeek 也未
提供按 Key 计费的公开 API，因此个人花费必须走平台登录态这一条路。
"""

import argparse
import json
import os
import re
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timedelta, timezone
from decimal import Decimal, InvalidOperation
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode
from urllib.request import Request, urlopen

API_BASE = "https://api.deepseek.com"
PLATFORM_BASE = "https://platform.deepseek.com"
BALANCE_PATH = "/user/balance"
COST_PATH = "/api/v0/usage/by_api_key/cost"
KEYS_PATH = "/api/v0/users/get_api_keys"
# 平台单次查询按天分桶且上限 31 个桶，因此长区间要拆成不超过 30 天的窗口累加。
MAX_WINDOW_SEC = 30 * 86400
DEFAULT_DAYS = 30
HTTP_TIMEOUT_SEC = 30
HTTP_RETRIES = 2
# 平台接口有 WAF，非浏览器 UA 会被拦截成 HTML 错误页而不是 JSON。
USER_AGENT = (
    "Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 (KHTML, like Gecko) "
    "Chrome/131.0.0.0 Safari/537.36"
)
UNMAPPED_LABEL = "（未在名单中的 Key）"
DELETED_LABEL = "（已删除的 Key）"


class ApiError(RuntimeError):
    """接口返回了业务错误或无法解析的内容。"""


def mask_key(key: str) -> str:
    """遮蔽 API Key，只在输出中保留首尾，避免日志泄露密钥。"""
    if not key:
        return ""
    if len(key) <= 12:
        return key[:4] + "****"
    return f"{key[:7]}****{key[-4:]}"


def read_key_list(source: Path) -> list[tuple[str, str]]:
    """读取「姓名 + API Key」名单，兼容 `.env/API_KEY.csv` 和 KEY=value 形式。"""
    text = source.read_text(encoding="utf-8-sig")
    entries: list[tuple[str, str]] = []
    seen_keys: set[str] = set()

    for raw_line in text.splitlines():
        line = raw_line.strip().lstrip("\ufeff")
        if not line or line.startswith("#"):
            continue

        if "," in line:
            name, _, key = line.partition(",")
            name, key = name.strip().strip('"'), key.strip().strip('"')
            if name in ("姓名", "name", "Name", "") and key.lower().startswith("api"):
                continue  # 表头行
        elif "=" in line:
            name, _, key = line.partition("=")
            name, key = name.strip(), key.strip().strip('"').strip("'")
        else:
            continue

        if not key or not name or name == key:
            continue
        if key in seen_keys:
            print(f"警告: 名单中重复的 Key 已忽略: {mask_key(key)}", file=sys.stderr)
            continue
        seen_keys.add(key)
        entries.append((name, key))

    if not entries:
        raise ApiError(f"未能从 {source} 解析出任何 API Key")
    return entries


def request_json(url: str, headers: dict[str, str] | None = None) -> dict:
    """GET 一个 JSON 接口，对网络抖动做有限重试。"""
    merged = {"User-Agent": USER_AGENT, "Accept": "application/json, text/*"}
    merged.update(headers or {})

    last_error: Exception | None = None
    for attempt in range(HTTP_RETRIES + 1):
        try:
            request = Request(url, headers=merged, method="GET")
            with urlopen(request, timeout=HTTP_TIMEOUT_SEC) as response:
                body = response.read().decode("utf-8", errors="replace")
            if body.lstrip().startswith("<"):
                # 平台 WAF 会用 HTML 错误页代替 JSON，此时重试也不会变好。
                raise ApiError("接口返回 HTML 页面而非 JSON（疑似平台 WAF 拦截）")
            return json.loads(body)
        except HTTPError as error:
            body = error.read().decode("utf-8", errors="replace")
            # 4xx 是确定性失败，重试没有意义；5xx 与网络错误才值得再试一次。
            if error.code < 500:
                raise ApiError(f"HTTP {error.code}: {body[:200]}") from error
            last_error = ApiError(f"HTTP {error.code}: {body[:200]}")
        except (URLError, TimeoutError, json.JSONDecodeError) as error:
            last_error = ApiError(f"请求失败: {error}")
        if attempt < HTTP_RETRIES:
            time.sleep(1 + attempt)
    raise last_error if last_error is not None else ApiError("请求失败")


def platform_get(token: str, path: str, params: dict | None = None) -> dict:
    """调用平台登录态接口，展开 `data.biz_data` 并检查业务错误码。"""
    url = PLATFORM_BASE + path
    if params:
        url = f"{url}?{urlencode(params, doseq=True)}"
    payload = request_json(
        url,
        {
            "Authorization": f"Bearer {token}",
            "Referer": PLATFORM_BASE + "/usage",
            "Origin": PLATFORM_BASE,
        },
    )

    code = payload.get("code")
    if code not in (0, None):
        message = str(payload.get("msg") or payload)
        if code == 40002:
            raise ApiError("缺少平台登录态: 请通过 --token 提供 userToken")
        if code == 40003:
            raise ApiError(
                "平台登录态无效或已过期: 重新登录 platform.deepseek.com 后"
                "从 localStorage 的 userToken 复制新值"
            )
        raise ApiError(f"平台接口返回错误 {code}: {message}")

    data = payload.get("data") or {}
    biz_code = data.get("biz_code")
    if biz_code not in (0, None):
        raise ApiError(f"平台接口业务错误 {biz_code}: {data.get('biz_msg')}")
    return data.get("biz_data") or {}


def resolve_token(arguments: argparse.Namespace) -> str:
    """按参数、文件、环境变量的顺序取平台登录态。"""
    if arguments.token:
        raw = arguments.token.strip()
    elif arguments.token_file:
        raw = arguments.token_file.read_text(encoding="utf-8").strip()
    else:
        raw = (os.environ.get("DEEPSEEK_PLATFORM_TOKEN") or "").strip()

    if not raw:
        return ""
    # 浏览器里 localStorage 的值是 JSON（{"value": "..."}），两种形态都接受。
    if raw.startswith("{"):
        try:
            parsed = json.loads(raw)
        except json.JSONDecodeError:
            return raw
        for field in ("value", "token", "accessToken", "access_token"):
            value = parsed.get(field)
            if isinstance(value, str) and value:
                return value
        if "value" in parsed:
            return ""  # localStorage 里的 {"value": null} 表示当前未登录
    return raw


def time_window(arguments: argparse.Namespace) -> tuple[int, int, int]:
    """返回统计区间的 (start, end, tz)，单位为秒，按整点时区对齐到当地零点。"""
    local_offset = datetime.now().astimezone().utcoffset() or timedelta(0)
    tz_sec = arguments.tz_hours * 3600 if arguments.tz_hours is not None else int(
        local_offset.total_seconds()
    )
    tz_sec -= tz_sec % 3600  # 平台只接受整点时区偏移

    def parse_day(text: str) -> int:
        day = None
        try:
            day = datetime.fromisoformat(text)
        except ValueError as error:
            raise ApiError(f"无法解析日期 {text!r}，请使用 YYYY-MM-DD") from error
        if day.tzinfo is None:
            day = day.replace(tzinfo=timezone(timedelta(seconds=tz_sec)))
        return int(day.timestamp())

    now = int(time.time())
    end = parse_day(arguments.end) if arguments.end else now
    if arguments.start:
        start = parse_day(arguments.start)
    else:
        start = end - arguments.days * 86400
    if end <= start:
        raise ApiError("统计区间的结束时间必须晚于开始时间")
    return start, end, tz_sec


def iter_windows(start: int, end: int) -> list[tuple[int, int]]:
    """把长区间拆成窗口，绕开平台单次查询的天桶数量上限。"""
    windows: list[tuple[int, int]] = []
    cursor = start
    while cursor < end:
        stop = min(cursor + MAX_WINDOW_SEC, end)
        windows.append((cursor, stop))
        cursor = stop
    return windows


def parse_amount(value: object) -> Decimal:
    """把接口里的字符串金额转成 Decimal，避免浮点累加误差。"""
    try:
        return Decimal(str(value))
    except (InvalidOperation, ValueError):
        return Decimal(0)


def fetch_balance(key: str) -> list[dict]:
    """查询单个 API Key 的账户余额信息。"""
    payload = request_json(
        API_BASE + BALANCE_PATH, {"Authorization": f"Bearer {key}"}
    )
    return payload.get("balance_infos") or []


def fetch_cost_window(token: str, start: int, end: int, tz_sec: int) -> list[dict]:
    """查询一个时间窗口内按 API Key 分组的费用，返回各币种的 series 列表。"""
    biz_data = platform_get(
        token,
        COST_PATH,
        {"start": start, "end": end, "tz": tz_sec},
    )
    currency_blocks = biz_data.get("data") or []
    rows: list[dict] = []
    for block in currency_blocks:
        currency = block.get("currency") or "CNY"
        for series in block.get("series") or []:
            cost = sum(
                (
                    parse_amount(bucket.get("cost"))
                    for bucket in series.get("buckets") or []
                ),
                Decimal(0),
            )
            rows.append(
                {
                    "currency": currency,
                    "api_key": series.get("api_key") or {},
                    "cost": cost,
                }
            )
    return rows


def collect_costs(
    token: str, start: int, end: int, tz_sec: int
) -> tuple[dict[tuple[str, str], Decimal], dict[str, dict]]:
    """累加所有窗口的花费。

    返回 (花费, Key 元信息)：花费键为 (tracking_id, currency)，Key 元信息按
    tracking_id 汇总，记录接口自带的 name 与 sensitive_id。
    """
    windows = iter_windows(start, end)
    totals: dict[tuple[str, str], Decimal] = {}
    observed: dict[str, dict] = {}
    with ThreadPoolExecutor(max_workers=4) as pool:
        results = pool.map(
            lambda window: fetch_cost_window(token, window[0], window[1], tz_sec),
            windows,
        )
        for rows in results:
            for row in rows:
                api_key = row["api_key"]
                tracking_id = str(api_key.get("tracking_id") or "null")
                totals_key = (tracking_id, row["currency"])
                totals[totals_key] = totals.get(totals_key, Decimal(0)) + row["cost"]
                meta = observed.setdefault(
                    tracking_id, {"name": "", "sensitive_id": ""}
                )
                if api_key.get("name"):
                    meta["name"] = str(api_key["name"])
                if api_key.get("sensitive_id"):
                    meta["sensitive_id"] = str(api_key["sensitive_id"])
    return totals, observed


def fetch_platform_keys(token: str) -> dict[str, dict]:
    """列出平台上的 API Key，返回 tracking_id 到 Key 元信息的映射。

    这一步只是为了让映射更准；接口不可用时仍可用用量接口自带的 Key 信息。
    """
    try:
        biz_data = platform_get(token, KEYS_PATH)
    except ApiError as error:
        print(f"提示: 读取 Key 列表失败，改用用量接口自带的 Key 信息（{error}）", file=sys.stderr)
        return {}
    keys: dict[str, dict] = {}
    for item in biz_data.get("api_keys") or []:
        tracking_id = item.get("tracking_id")
        if tracking_id is None:
            continue
        keys[str(tracking_id)] = {
            "name": item.get("name") or "",
            "sensitive_id": item.get("sensitive_id") or "",
            "key_type": item.get("key_type") or "",
        }
    return keys


def masked_match(masked: str, plaintext: str) -> bool:
    """判断平台遮蔽后的 Key 是否对应名单里的明文 Key。

    遮蔽形态随平台版本变化（`sk-abc****xyz`、`sk-abc...xyz` 等），因此把遮蔽符
    统一当成通配符，按前后可见片段匹配，比固定截取更稳。
    """
    if not masked or not plaintext:
        return False
    # re.escape 把遮蔽符转成 `\*`/`\.`，这里再把这些转义序列换成通配 `.*`。
    pattern = re.sub(r"(\\\*|\\\.)+", ".*", re.escape(masked))
    return re.fullmatch(pattern, plaintext) is not None


def placeholder_match(masked: str, plaintext: str) -> bool:
    """遮蔽串被截断成「前缀+后缀」且没有通配符时的兜底匹配。"""
    visible = [part for part in re.split(r"[\*\.]+", masked) if part]
    if not visible:
        return False
    return plaintext.startswith(visible[0]) and all(part in plaintext for part in visible)


def build_key_labels(
    token: str,
    entries: list[tuple[str, str]],
    observed: dict[str, dict],
) -> dict[str, str]:
    """把 tracking_id 映射成名单中的姓名。"""
    platform_keys = fetch_platform_keys(token)
    labels: dict[str, str] = {}

    for tracking_id, meta in observed.items():
        if tracking_id == "null":
            # 平台把已删除的 Key 归到 tracking_id 为 null 的一组，无法归属个人。
            labels[tracking_id] = DELETED_LABEL
            continue

        info = {**meta, **platform_keys.get(tracking_id, {})}
        name = str(info.get("name") or "").strip()
        sensitive_id = str(info.get("sensitive_id") or "").strip()

        # 先按姓名精确匹配，再退回用遮蔽 Key 的可见片段匹配名单里的明文 Key。
        matched = next(
            (person for person, _key in entries if name and person == name), None
        )
        if matched is None and sensitive_id:
            matched = next(
                (person for person, key in entries if masked_match(sensitive_id, key)),
                None,
            )
        if matched is None and sensitive_id:
            matched = next(
                (person for person, key in entries if placeholder_match(sensitive_id, key)),
                None,
            )
        if matched is not None:
            labels[tracking_id] = matched
            continue

        label = f"{name} {mask_key(sensitive_id)}".strip() if name else mask_key(sensitive_id)
        labels[tracking_id] = label or UNMAPPED_LABEL
    return labels


def format_amount(value: Decimal) -> str:
    """格式化金额：至少两位小数，最多四位，去掉多余尾零。"""
    text = f"{value:.4f}"
    integer, _, fraction = text.partition(".")
    return f"{integer}.{fraction.rstrip('0').ljust(2, '0')}"


def print_table(headers: list[str], rows: list[list[str]], align_right: set[int]) -> None:
    """按显示宽度对齐打印表格（中文按两个字符宽度计算）。"""

    def width(text: str) -> int:
        return sum(2 if ord(char) > 0x2E80 else 1 for char in text)

    widths = [width(header) for header in headers]
    for row in rows:
        for index, cell in enumerate(row):
            widths[index] = max(widths[index], width(cell))

    def pad(text: str, size: int, right: bool) -> str:
        filler = " " * (size - width(text))
        return filler + text if right else text + filler

    header_cells = [
        pad(header, widths[i], i in align_right) for i, header in enumerate(headers)
    ]
    print("  ".join(header_cells))
    print("  ".join("-" * widths[i] for i in range(len(headers))))
    for row in rows:
        cells = [
            pad(cell, widths[i], i in align_right) for i, cell in enumerate(row)
        ]
        print("  ".join(cells))


def report_cost(
    arguments: argparse.Namespace, entries: list[tuple[str, str]], token: str
) -> int:
    """官方模式：按名单汇总每个人的花费。"""
    start, end, tz_sec = time_window(arguments)
    totals, observed = collect_costs(token, start, end, tz_sec)
    labels = build_key_labels(token, entries, observed)

    currencies = sorted({currency for (_tracking, currency) in totals}) or ["CNY"]
    per_person: dict[str, dict[str, Decimal]] = {}
    for (tracking_id, currency), amount in totals.items():
        labels.setdefault(tracking_id, UNMAPPED_LABEL)
        person = labels[tracking_id]
        per_person.setdefault(
            person, {currency: Decimal(0) for currency in currencies}
        )
        amounts = per_person[person]
        amounts[currency] = amounts.get(currency, Decimal(0)) + amount
    for person, _key in entries:
        per_person.setdefault(person, {currency: Decimal(0) for currency in currencies})

    tail = datetime.fromtimestamp(end, timezone(timedelta(seconds=tz_sec)))
    head = datetime.fromtimestamp(start, timezone(timedelta(seconds=tz_sec)))
    print(f"统计区间: {head:%Y-%m-%d} ~ {tail:%Y-%m-%d}（时区 UTC{tz_sec // 3600:+d}）")

    ordered = sorted(
        per_person.items(),
        key=lambda item: sum(item[1].values()),
        reverse=True,
    )
    headers = ["姓名"] + [f"花费({currency})" for currency in currencies] + ["API Key"]
    key_by_person = {person: key for person, key in entries}
    rows: list[list[str]] = []
    for person, amounts in ordered:
        key_text = mask_key(key_by_person[person]) if person in key_by_person else "-"
        rows.append(
            [person]
            + [format_amount(amounts.get(currency, Decimal(0))) for currency in currencies]
            + [key_text]
        )

    grand_totals = [
        sum(
            (amounts.get(currency, Decimal(0)) for amounts in per_person.values()),
            Decimal(0),
        )
        for currency in currencies
    ]
    rows.append(["合计"] + [format_amount(value) for value in grand_totals] + [""])
    print_table(headers, rows, align_right=set(range(1, 1 + len(currencies))))

    if arguments.json:
        payload = {
            "range": {"start": start, "end": end, "tz": tz_sec},
            "people": {
                person: {
                    currency: format_amount(amounts.get(currency, Decimal(0)))
                    for currency in currencies
                }
                for person, amounts in ordered
            },
            "total": {
                currency: format_amount(value)
                for currency, value in zip(currencies, grand_totals)
            },
        }
        print(json.dumps(payload, ensure_ascii=False, indent=2))
    return 0


def report_balance(entries: list[tuple[str, str]]) -> int:
    """余额模式：只用 API Key 查询账户余额，顺带核对 Key 是否可用。"""
    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(lambda item: (item, query_balance(item[1])), entries))

    rows: list[list[str]] = []
    seen_balances: set[tuple[str, Decimal]] = set()
    for (person, key), outcome in results:
        if isinstance(outcome, Exception):
            rows.append([person, mask_key(key), f"查询失败: {outcome}"])
            continue
        for info in outcome:
            currency = info.get("currency") or "CNY"
            total = parse_amount(info.get("total_balance"))
            seen_balances.add((currency, total))
            rows.append(
                [
                    person,
                    mask_key(key),
                    currency,
                    format_amount(total),
                    format_amount(parse_amount(info.get("granted_balance"))),
                    format_amount(parse_amount(info.get("topped_up_balance"))),
                ]
            )

    print_table(
        ["姓名", "API Key", "币种", "账户余额", "赠送余额", "充值余额"],
        rows,
        align_right={3, 4, 5},
    )

    if len(seen_balances) == 1:
        print(
            "\n注意: 名单中所有 Key 属于同一账号，余额完全相同，"
            "余额接口无法区分个人消费；要按人统计请用 --mode cost 并提供平台登录态。"
        )
    return 0


def query_balance(key: str) -> list[dict] | Exception:
    """查询余额并把异常作为结果返回，便于在表格里逐行报错。"""
    try:
        return fetch_balance(key)
    except ApiError as error:
        return error


def main() -> int:
    default_source = Path(__file__).resolve().parent.parent / ".env/API_KEY.csv"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["cost", "balance"], default="cost",
                        help="cost=官方按 Key 花费（需平台登录态），balance=仅查余额")
    parser.add_argument("--source", type=Path, default=default_source,
                        help="Key 名单文件，默认 .env/API_KEY.csv")
    parser.add_argument("--token", help="platform.deepseek.com 的 userToken")
    parser.add_argument("--token-file", type=Path, help="保存 userToken 的文件")
    parser.add_argument("--days", type=int, default=DEFAULT_DAYS,
                        help="从当前时间往前统计的天数，默认 30")
    parser.add_argument("--start", help="统计起始日期 YYYY-MM-DD")
    parser.add_argument("--end", help="统计结束日期 YYYY-MM-DD")
    parser.add_argument("--tz-hours", type=int, default=None,
                        help="统计时区偏移（小时），默认本机时区")
    parser.add_argument("--json", action="store_true", help="额外输出 JSON")
    arguments = parser.parse_args()

    try:
        entries = read_key_list(arguments.source)
    except (OSError, ApiError) as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2

    if arguments.mode == "balance":
        return report_balance(entries)

    token = resolve_token(arguments)
    if not token:
        print(
            "错误: 官方花费统计需要平台登录态（API Key 本身查不到花销）。\n"
            "获取方式: 浏览器登录 https://platform.deepseek.com ，按 F12 打开控制台执行\n"
            "  copy(localStorage.userToken)\n"
            "再把剪贴板内容传给本脚本:\n"
            "  python3 scripts/apiKeyUsage.py --token '<粘贴>'  \n"
            "或写入环境变量 DEEPSEEK_PLATFORM_TOKEN 后直接运行本脚本。\n"
            "只想核对账户余额可先运行: python3 scripts/apiKeyUsage.py --mode balance",
            file=sys.stderr,
        )
        return 2

    try:
        return report_cost(arguments, entries, token)
    except ApiError as error:
        print(f"错误: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
