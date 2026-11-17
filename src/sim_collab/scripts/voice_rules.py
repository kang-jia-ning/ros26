"""Parse text commands using the shared, ordered vocabulary."""

import unicodedata
from pathlib import Path

import yaml


def normalize(text):
    """Discard spacing and Unicode punctuation in ASR and typed text."""
    return ''.join(
        char for char in text
        if not char.isspace() and not unicodedata.category(char).startswith('P')
    )


def load_rules(path):
    """Read and validate the voice vocabulary and options."""
    with Path(path).expanduser().open(encoding='utf-8') as stream:
        rules = yaml.safe_load(stream)
    if not isinstance(rules, dict) or not isinstance(rules.get('items'), dict) or not rules['items']:
        raise ValueError('语音规则需要配置 items 词表')

    def check_words(words, name):
        if not isinstance(words, list) or any(not isinstance(word, str) or not normalize(word)
                                               for word in words):
            raise ValueError('语音规则 {} 必须是非空词条的列表'.format(name))

    for item, words in rules['items'].items():
        check_words(words, 'items.{}'.format(item))
    for name in ('wake_word', 'ignore_words'):
        check_words(rules.get(name, []), name)
    for name in ('wake_required', 'confirm_required'):
        if not isinstance(rules.get(name, False), bool):
            raise ValueError('语音规则 {} 必须是布尔值'.format(name))
    if rules.get('wake_required') and not rules.get('wake_word'):
        raise ValueError('启用唤醒时需要配置 wake_word')
    return rules


def parse(text, rules):
    """Return the first item named in a command and retain its original text."""
    sentence = normalize(text)
    result = {'item': None, 'matched_by': 'none', 'raw': text}
    if not sentence or any(normalize(word) in sentence for word in rules.get('ignore_words', [])):
        return result
    if rules.get('wake_required') and not any(normalize(word) in sentence
                                              for word in rules.get('wake_word', [])):
        return result

    first = len(sentence)
    for item, words in rules['items'].items():
        for word in words:
            index = sentence.find(normalize(word))
            if 0 <= index < first:
                first = index
                result.update(item=item, matched_by='keyword')
    return result
