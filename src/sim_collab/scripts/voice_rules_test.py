#!/usr/bin/env python3
"""Report the eight reference cases at the parser boundary."""

from pathlib import Path

from voice_rules import load_rules, parse


def main():
    rules = load_rules(Path(__file__).resolve().parents[1] / 'config' / 'voice_rules.yaml')
    cases = (
        ('小车，把食品送到仓库', 'Food'),
        ('小车，把电子产品送过去', 'Electronics'),
        ('小车，把日用品送一下', 'Daily_Necessities'),
        ('送一下', None),
        ('小车，把食品和电子都送过去', 'Food'),
        ('实车把食品送到仓库', None),
        ('  \t', None),
        ('把食品送到仓库', None),
    )

    print('编号 | 文本 | 预期 | 解析 | 结果')
    failures = 0
    for number, (text, expected) in enumerate(cases, start=1):
        result = parse(text, rules)
        expected_match = 'keyword' if expected else 'none'
        passed = result == {'item': expected, 'matched_by': expected_match, 'raw': text}
        failures += not passed
        print('{} | {!r} | {} | {} | {}'.format(
            number, text, expected, result['item'], '通过' if passed else '失败',
        ))

    assert parse('小车，把电子和食品送过去', rules)['item'] == 'Electronics'
    assert parse('小车，把 日、用 品 送过去', rules)['item'] == 'Daily_Necessities'
    assert parse('小车，真车把食品送过去', rules)['item'] is None
    print('第 8 条只检查文本解析。任务进行中拒绝接单由调度节点验收。')
    return 1 if failures else 0


if __name__ == '__main__':
    raise SystemExit(main())
