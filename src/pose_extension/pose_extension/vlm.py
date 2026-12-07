"""Describe a person with a vision-language model behind an OpenAI-style chat endpoint (llama-server running Gemma 4 E4B with its mmproj, or any vision model). ROS-free.

One image in, a fixed JSON out: clothes, hair, glasses, gender, age. About 1.2 s per look on the RTX 3080 laptop with Gemma 4 E4B Q4_0 (measured on person crops). The model can
be wrong or invent things: the node votes over looks, keeps the detectors' clothes colour when they disagree, and says nothing when the looks do not agree.
Needs a server with vision: `llama-server -hf ggml-org/gemma-4-E4B-it-GGUF:Q4_0` loads the mmproj itself (look for "loaded multimodal model" in its log).
"""
import base64
import json
import re
import urllib.error
import urllib.request

import cv2

PROMPT = ('Describe the person in this photo as JSON with exactly these keys: top_colour, top_type, bottom_colour, hair_colour, hair_length (bald, short, medium or long), '
          'hair_style (one or two words, e.g. straight, curly, ponytail, bun, braids), glasses (yes or no), accessories (a short list of what is visible: hat, earrings, necklace, '
          'watch, scarf, mask, headphones, bracelet, tie; empty list when none), gender (man or woman), age_estimate (a number). Colours are one plain word. '
          'Only what you can see; use null for anything not visible. Output only the JSON.')

SCENE_PROMPT = ('The person inside the green box is a guest. Answer as JSON with exactly these keys: where (a short phrase for where the guest is, relative to furniture or objects, '
                'e.g. "sitting on the couch next to the tv"), with (a short phrase naming who is right next to the guest, e.g. "a woman in a red top", or null when they are alone). '
                'Only what you can see. Output only the JSON.')


def parse_scene(text):
    """{'where': 'sitting on the couch', 'with': 'a woman in a red top' | ''}; {} when there is no JSON object in the reply."""
    m = re.search(r'\{.*\}', text, re.S)
    try:
        d = json.loads(m.group(0)) if m else {}
    except ValueError:
        d = {}
    if not d:
        return {}
    word = lambda v: str(v).strip() if isinstance(v, str) and v.strip().lower() not in ('', 'null', 'none', 'nobody', 'no one', 'alone', 'unknown', 'n/a') else ''    # noqa: E731
    return {'where': word(d.get('where')), 'with': word(d.get('with'))}


def parse(text):
    """The JSON the model wrote -> {'top': 'black', 'top_type': 't-shirt', 'bottom': '', 'hair': 'black', 'hair_style': 'short', 'glasses': 'yes'|'no'|'',
    'gender': 'man'|'woman'|'', 'age': int|0}; {} when there is no JSON object in the reply (code fences and chatter around it are ignored)."""
    m = re.search(r'\{.*\}', text, re.S)
    if not m:
        return {}
    try:
        d = json.loads(m.group(0))
    except ValueError:
        return {}
    word = lambda v: str(v).strip().lower() if isinstance(v, (str, int)) and str(v).strip().lower() not in ('', 'null', 'none', 'unknown', 'n/a') else ''    # noqa: E731
    gender = word(d.get('gender'))
    gender = 'man' if gender in ('man', 'male', 'boy') else 'woman' if gender in ('woman', 'female', 'girl') else ''
    glasses = word(d.get('glasses'))
    try:
        age = int(float(str(d.get('age_estimate', d.get('age', 0))).split('-')[0]))
    except ValueError:
        age = 0
    acc = d.get('accessories')
    acc = ', '.join(word(a) for a in acc if word(a)) if isinstance(acc, list) else word(acc)
    return {'hair_length': word(d.get('hair_length')), 'accessories': '' if acc in ('none', 'no') else acc, 'top': word(d.get('top_colour')), 'top_type': word(d.get('top_type')), 'bottom': word(d.get('bottom_colour')), 'hair': word(d.get('hair_colour')),
            'hair_style': word(d.get('hair_style')), 'glasses': 'yes' if glasses in ('yes', 'true') else 'no' if glasses in ('no', 'false') else '',
            'gender': gender, 'age': age if 1 <= age <= 110 else 0}


def combine(looks, min_share=1.0):
    """Several parse() results -> one: gender only when at least `min_share` of the looks that gave one agree (default: all), age = median of the plausible ones, every other
    key its most common non-empty value. {} when no look gave anything."""
    looks = [l for l in looks if l]
    if not looks:
        return {}
    out = {}
    for k in ('top', 'top_type', 'bottom', 'hair', 'hair_length', 'hair_style', 'accessories', 'glasses'):
        vals = [l[k] for l in looks if l.get(k)]
        out[k] = max(set(vals), key=vals.count) if vals else ''
    g = [l['gender'] for l in looks if l.get('gender')]
    best = max(set(g), key=g.count) if g else ''
    out['gender'] = best if g and g.count(best) / len(g) >= min_share else ''
    ages = sorted(l['age'] for l in looks if l.get('age'))
    out['age'] = ages[len(ages) // 2] if ages else 0
    return out


FEATURES = ('gender', 'age', 'top', 'bottom', 'hair', 'glasses', 'accessories')      # what describe_features may name, in any order


def chosen_sentence(a, features, limit=0):
    """Only the named features, in that order, at most `limit` of them (0 = all): 'a woman, wearing a red shirt, with long black hair and glasses'. The
    meeting's agreed list goes in param describe_features (pose_extension_node, extensions.yaml); a feature the model could not see is skipped, never guessed."""
    phrase = {
        'gender': a.get('gender') and 'a ' + a['gender'],
        'age': a.get('age') and f"about {a['age']} years old",
        'top': ' '.join(w for w in (a.get('top'), a.get('top_type')) if w) and 'wearing a ' + ' '.join(w for w in (a.get('top'), a.get('top_type')) if w),
        'bottom': a.get('bottom') and f"{a['bottom']} trousers",
        'hair': (a.get('hair') or a.get('hair_style') or a.get('hair_length')) and 'with ' + ' '.join(w for w in (a.get('hair_length'), a.get('hair_style'), a.get('hair'), 'hair') if w),
        'glasses': {'yes': 'wearing glasses', 'no': 'not wearing glasses'}.get(a.get('glasses', '')),
        'accessories': a.get('accessories') and 'with ' + a['accessories'],
    }
    parts = [phrase[f] for f in features if f in phrase and phrase[f]]
    parts = parts[:limit] if limit else parts
    return ', '.join(parts[:-1]) + (' and ' if len(parts) > 1 else '') + parts[-1] if parts else ''


def sentence(a, features=None, limit=0):
    """'a man of about 25 wearing a black t-shirt, with short black hair and glasses' from a combine() result; '' when nothing certain. features: only those, see chosen_sentence."""
    if features:
        return chosen_sentence(a, features, limit)
    who = ('a ' + a['gender'] if a.get('gender') else 'a person') + (f' of about {a["age"]}' if a.get('age') else '')
    wear = ' '.join(w for w in (a.get('top'), a.get('top_type')) if w)
    parts = [who + (f' wearing a {wear}' if wear else '')]
    withs = [' '.join(w for w in (a.get('hair_length'), a.get('hair_style'), a.get('hair'), 'hair') if w)] if a.get('hair') or a.get('hair_style') or a.get('hair_length') else []
    if a.get('glasses') == 'yes':
        withs.append('glasses')
    withs += [x.strip() for x in a.get('accessories', '').split(',') if x.strip()]
    if withs:
        parts.append('with ' + (', '.join(withs[:-1]) + ' and ' if len(withs) > 1 else '') + withs[-1])
    s = ', '.join(parts)
    return s if (a.get('gender') or a.get('top') or a.get('hair') or a.get('glasses') == 'yes') else ''


def ask(url, bgr, timeout=20.0, prompt=PROMPT):
    """One look: the model's raw reply for a BGR image. Raises RuntimeError with a readable reason (no server, no vision, timeout)."""
    h, w = bgr.shape[:2]
    if max(h, w) > 640:          # image tokens, and so the time per look, grow with the picture; 640 px still shows glasses, hair and a shirt (a full 1280x720 frame took 10-14 s on the busy GPU)
        bgr = cv2.resize(bgr, (int(w * 640 / max(h, w)), int(h * 640 / max(h, w))), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode('.jpg', bgr)
    if not ok:
        raise RuntimeError('cannot encode the image')
    body = {'model': 'default', 'max_tokens': 200, 'temperature': 0.1, 'messages': [{'role': 'user', 'content': [
        {'type': 'image_url', 'image_url': {'url': 'data:image/jpeg;base64,' + base64.b64encode(buf.tobytes()).decode()}}, {'type': 'text', 'text': prompt}]}]}
    req = urllib.request.Request(url.rstrip('/') + '/v1/chat/completions', json.dumps(body).encode(), {'Content-Type': 'application/json'})
    try:
        return json.load(urllib.request.urlopen(req, timeout=timeout))['choices'][0]['message']['content']
    except urllib.error.HTTPError as e:
        raise RuntimeError(f'the vision server refused the image ({e.code}): is it started with a multimodal model (mmproj)?') from None
    except (urllib.error.URLError, OSError) as e:
        raise RuntimeError(f'no vision server at {url}: {e}') from None
    except (KeyError, ValueError, IndexError):
        raise RuntimeError('the vision server gave an unreadable reply') from None


def locate_prompt(item):
    return (f'Several drinks stand next to each other. Which one is "{item}"? Read the labels. Answer as JSON with exactly one key: x = the horizontal centre of that drink '
            f'as a number from 0.0 (left edge of the picture) to 1.0 (right edge), or -1 when no drink is labelled "{item}". Only what you can see. Output only the JSON.')


def parse_locate(text):
    """x in 0..1 from the model's JSON answer, None when the drink is not there or the answer is not usable."""
    try:
        x = float(json.loads(text[text.index('{'):text.rindex('}') + 1])['x'])
    except (ValueError, KeyError, TypeError):
        return None
    return x if 0.0 <= x <= 1.0 else None
