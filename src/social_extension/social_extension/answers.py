"""Pull a name or a favourite drink out of a spoken sentence (no LLM, no model)."""
import re

_NAME = [r"\b(?:my name is|my name's|name is)\s+([a-z][a-z'-]*)", r"\bcall me\s+([a-z][a-z'-]*)",
         r"\bi am\s+([a-z][a-z'-]*)", r"\bi'?m\s+([a-z][a-z'-]*)", r"\bit(?:'?s| is)\s+([a-z][a-z'-]*)",
         r"\bthis is\s+([a-z][a-z'-]*)"]
_DRINK = [r"\b(?:my )?favou?rite drink is\s+(.+)", r"\bi (?:would|'d) like\s+(.+)",
          r"\bi (?:really |just |usually |always |also |would )?(?:like|love|prefer|drink)\s+(.+)", r"\bi want\s+(.+)", r"\bbring me\s+(.+)"]
_FILLER = {'a', 'an', 'the', 'some', 'um', 'uh', 'please', 'hello', 'hi', 'hey', 'well', 'just', 'so', 'there',
           'you', 'thanks', 'thank', 'okay', 'ok', 'yes', 'yeah', 'sure', 'not', 'what', 'it', 'this', 'that', 'here', 'fine', 'good', 'great',
           'sorry', "i'm", 'im', 'i', 'am', 'is', 'are', 'was', 'be', 'to', 'of', 'and', 'but', 'still', 'going', 'back', 'trying', 'looking', 'afraid', 'glad', 'happy'}     # "I'm not sure what it is" is not the name "not"


def _clean(text):
    return re.sub(r"[^a-z' \-]", ' ', text.lower())


def soundex(word):
    """Four-character Soundex key ('jane' and 'jain' -> J500), the usual cheap way to match a misheard name."""
    w = re.sub(r'[^a-z]', '', word.lower())
    if not w:
        return ''
    code = {c: d for d, cs in {'1': 'bfpv', '2': 'cgjkqsxz', '3': 'dt', '4': 'l', '5': 'mn', '6': 'r'}.items() for c in cs}
    out, last = w[0].upper(), code.get(w[0], '')
    for c in w[1:]:
        d = code.get(c, '')
        if d and d != last:
            out += d
        if c not in 'hw':
            last = d
    return (out + '000')[:4]


def snap_word(heard, choices, cutoff=0.8):
    """The list entry a misheard word most likely is ('jain' -> 'jane'), or '' when none is close: the characters match well (cutoff), or
    the Soundex keys match and at least 60% of the characters do. shortcut: spelling + Soundex only; no real phonetic model."""
    import difflib
    heard, best, best_r = heard.lower(), '', 0.0
    for c in choices:
        r = difflib.SequenceMatcher(None, heard, c.lower()).ratio()
        if (r >= cutoff or (r >= 0.6 and soundex(heard) == soundex(c))) and r > best_r:
            best, best_r = c, r
    return best


def extract_name(text, names=(), strict=False, snap=True):
    """'My name is Alice.' -> 'alice'; a lone word ('Bob') is taken as the name; '' if nothing usable.

    With a `names` list (the venue's): a heard word that is on it wins wherever it is in the sentence, a near miss is snapped to it
    ('jain' -> 'jane'), and with strict=True a name that is not close to any list entry is NOT accepted (the caller asks again: a wrong name
    costs points, asking again does not)."""
    t = _clean(text)
    if names:
        listed = {n.lower() for n in names}
        for w in t.split():
            if w in listed:
                return w
    cand = ''
    for pat in _NAME:
        m = re.search(pat, t)
        if m and m.group(1) not in _FILLER:
            cand = re.sub(r"[^a-z]", '', m.group(1))
            break
    if not cand:
        words = [w for w in t.split() if w not in _FILLER]
        cand = re.sub(r"[^a-z]", '', words[0]) if len(words) == 1 else ''
    if not cand or not names:
        return cand
    return (snap_word(cand, [n.lower() for n in names]) if snap else '') or ('' if strict else cand)


# FIXED by the rules of the task (final, not configurable): the robot never answers or repeats an interest that is not one of these.
INTERESTS = ('gardening', 'science fiction', 'cooking', 'hiking', 'photography', 'classical music', 'board games', 'football')


def extract_interest(text):
    """'I like hiking.' -> 'hiking': the listed interest named in the answer (a near miss of the whole answer snaps to one); '' for anything else."""
    t = ' '.join(_clean(text).split())
    for x in sorted(INTERESTS, key=len, reverse=True):
        if re.search(rf'\b{re.escape(x)}\b', t):
            return x
    return snap_word(t, INTERESTS) if t else ''


def common_interest(people):
    """people: [(name, interest)]; the first interest two or more of them share, as a sentence ('Maya and Nina both like hiking.', 'A, B and C all like hiking.'), '' when none."""
    for _, interest in people:
        names = [n for n, i in people if interest and i == interest and n]
        if len(names) >= 2:
            who = names[0] if len(names) == 1 else ', '.join(names[:-1]) + ' and ' + names[-1]
            return f"{who} {'both' if len(names) == 2 else 'all'} like {interest}."
    return ''


# FINAL drink names (param/vocab.yaml drinks) and how guests say the old detector classes: jasmine green tea is green tea, coffee is kopi-o, juice is mix juice, cola is coke.
DRINK_ALIASES = {'jasmine green tea': 'green tea', 'jasmine tea': 'green tea', 'black coffee': 'kopi-o', 'coffee': 'kopi-o', 'kopi o': 'kopi-o', 'kopi oh': 'kopi-o', 'kopi ou': 'kopi-o', 'kopio': 'kopi-o', 'copy o': 'kopi-o', 'copy oh': 'kopi-o', 'copy ou': 'kopi-o', 'coffee o': 'kopi-o', 'coffee oh': 'kopi-o', 'kopi': 'kopi-o', 'juice': 'mix juice', 'coca cola': 'coke', 'cola': 'coke'}


def extract_drink(text, drinks=(), snap=True):
    """'I like orange juice please.' -> 'orange juice'; '' if no drink phrase; a short bare phrase counts as the drink.
    With a `drinks` list a near miss is snapped to it ('orange juse' -> 'orange juice'); a phrase that is not on it is kept as heard."""
    t = ' '.join(_clean(text).split())
    for x in sorted((x.lower() for x in drinks), key=len, reverse=True):      # a listed drink named anywhere in the sentence wins ('i like to drink milk' -> milk)
        if re.search(rf'\b{re.escape(x)}\b', t):
            return x
    for a, canon in sorted(DRINK_ALIASES.items(), key=lambda kv: -len(kv[0])):      # another way to say a listed drink
        if canon in [x.lower() for x in drinks] and re.search(rf'\b{re.escape(a)}\b', t):
            return canon
    d = _extract_drink(text)
    return (snap_word(d, [x.lower() for x in drinks]) or d) if d and drinks and snap else d


def _extract_drink(text):
    t = ' '.join(w for w in _clean(text).split())
    for pat in _DRINK:
        m = re.search(pat, t)
        if m:
            words = [w for w in m.group(1).split() if w not in ('please', 'thanks', 'thank', 'you')]
            while words and (words[0] in _FILLER or words[0] in _LEAD):
                words.pop(0)
            return ' '.join(words[:4])
    words = [w for w in t.split() if w not in _FILLER]
    return ' '.join(words) if 0 < len(words) <= 3 else ''


_LEAD = {'to', 'drink', 'drinking', 'have', 'having', 'be', 'get', 'order', 'take'}     # 'i like to drink milk' -> milk, not 'to drink milk'
_YES = {'yes', 'yeah', 'yep', 'yup', 'yea', 'sure', 'correct', 'right', 'ok', 'okay', 'affirmative', 'definitely'}
_NO = {'no', 'nope', 'nah', 'wrong', 'incorrect', 'not', "don't", 'negative'}


def is_yes(text):
    """True for an affirmative answer ('Yes, that is right'); False for a no, an unclear answer, or both ('yes... no')."""
    words = set(_clean(text).split())
    return bool(words & _YES) and not words & _NO


_NO_WORDS = {'no', 'nope', 'nah', 'nothing', 'negative'}
_NO_PHRASES = ("that's all", 'that is all', "that's it", 'that is it', "i'm good", 'i am good', 'no thanks', 'no thank you')


def is_no(text):
    """True for 'no', 'nothing', "that's all", 'no thanks' (an empty or unheard answer counts as no); False when a yes is in it too ('yes ... no')."""
    t = _clean(text)
    if not t.strip():
        return True
    words = set(t.split())
    if words & _YES:
        return False
    return bool(words & _NO_WORDS) or any(ph in t for ph in _NO_PHRASES)


def _words(s):
    return ' '.join(re.findall(r"[a-z0-9']+", (s or '').lower()))


def heard_any(text, words):
    """True when one of the phrases (a comma separated string or a list) is in the heard text as whole words, case-insensitive:
    'please stop now' hears 'stop', 'nonstop' does not."""
    if isinstance(words, str):
        words = words.split(',')
    heard = f' {_words(text)} '
    return any(_words(w) and f' {_words(w)} ' in heard for w in words)


_PLACES = {'table': ('table', 'desk', 'counter'), 'shelf': ('shelf', 'shelves', 'cabinet', 'cupboard'),
           'bin': ('bin', 'dustbin', 'trash', 'rubbish', 'garbage', 'waste')}


def extract_place(text):
    """'put it in the dustbin' -> 'bin'; 'on the table' -> 'table'; '' when no arm place is named or two different ones are."""
    heard = set(_words(text).split())
    hits = [place for place, words in _PLACES.items() if heard & set(words)]
    return hits[0] if len(hits) == 1 else ''


_ONES = {w: i for i, w in enumerate('one two three four five six seven eight nine ten eleven twelve thirteen fourteen fifteen sixteen '
                                    'seventeen eighteen nineteen'.split(), 1)}
_TENS = {w: 10 * i for i, w in enumerate('twenty thirty forty fifty sixty seventy eighty ninety'.split(), 2)}


def extract_age(text):
    """'I am twenty five years old' / 'I'm 25' -> '25'; '' when no age from 1 to 120 is in it."""
    t = _clean(text).replace('-', ' ')
    digits = re.search(r"(?<![a-z])(\d{1,3})(?![a-z])", text.lower())
    if digits and 1 <= int(digits.group(1)) <= 120:
        return str(int(digits.group(1)))
    words, i = t.split(), 0
    while i < len(words):
        w = words[i]
        if w in _TENS:
            n = _TENS[w] + (_ONES[words[i + 1]] if i + 1 < len(words) and words[i + 1] in _ONES and _ONES[words[i + 1]] < 10 else 0)
            return str(n)
        if w in _ONES:
            return str(_ONES[w])
        i += 1
    return ''


_MAN = {'man', 'male', 'boy', 'guy', 'gentleman', 'he', 'him'}
_WOMAN = {'woman', 'female', 'girl', 'lady', 'she', 'her'}


def extract_gender(text):
    """'I am a woman' -> 'woman', 'male' -> 'man'; '' when neither word (or both) is heard."""
    words = set(_clean(text).replace('-', ' ').split())
    man, woman = bool(words & _MAN), bool(words & _WOMAN)
    return 'man' if man and not woman else 'woman' if woman and not man else ''


def extract_items(text, menu, limit=3):
    """'a cola and an apple please' -> ['bottle', 'apple'] with menu {'cola': 'bottle', 'apple': 'apple'}: the detector label of every menu phrase heard,
    in the order spoken, each phrase once (two phrases for one label give it twice), at most `limit`. Longer phrases first, so 'sparkling water' is not 'water'."""
    t = f' {_words(text)} '
    hits = []
    for phrase in sorted(menu, key=len, reverse=True):
        w = _words(phrase)
        i = t.find(f' {w} ') if w else -1
        if i >= 0 and not any(a <= i < b for a, b, _ in hits):
            hits.append((i, i + len(w) + 1, menu[phrase]))
    return [label for _, _, label in sorted(hits)][:limit]
