"""Render TeX formulas to native MathML while building the offline portal."""
import re
import subprocess
from html import escape

# Protect code first: shell dollar signs and examples must remain literal.
TOKENS = re.compile(r'(?P<code>^```[^\n]*\n.*?^```[^\n]*$|`[^`\n]+`)|'
                    r'(?P<display>(?:^\$\$[ \t]*\n(?P<block>.*?)^\$\$[ \t]*$)|'
                    r'(?:^\\\[[ \t]*\n(?P<bracket>.*?)^\\\][ \t]*$))|'
                    r'(?P<inline>\\\((?P<expr>[^\n]*?)\\\))', re.M | re.S)


def prepare_math(source):
    formulas = []

    def protect(match):
        if match.group('code'):
            return match.group()
        display = match.group('display') is not None
        if display:
            tex = (match.group('block') if match.group('block') is not None
                   else match.group('bracket')).strip()
        else:
            tex = match.group('expr').strip()
        token = f'PURENAVMATHTOKEN{len(formulas)}END'
        formulas.append((token, tex, display))
        return '\n\n' + token + '\n\n' if display else token

    protected = TOKENS.sub(protect, source)
    if not formulas:
        return protected, {}
    # Each expression is rendered separately in the same Pandoc invocation.
    payload = '\n\n'.join(('$$\n' + tex + '\n$$') if display else ('$' + tex + '$')
                          for _, tex, display in formulas)
    try:
        result = subprocess.run(
            ['pandoc', '-f', 'markdown+tex_math_dollars', '-t', 'html',
             '--mathml', '--wrap=none'], input=payload, text=True,
            capture_output=True, check=True)
    except FileNotFoundError as exc:
        raise RuntimeError('Building math documentation requires pandoc; install it before running buildDocs.py') from exc
    math = re.findall(r'<math\b.*?</math>', result.stdout, re.S)
    if result.stderr.strip() or len(math) != len(formulas):
        raise ValueError('Math rendering failed: ' + result.stderr.strip())
    replacements = {}
    for (token, tex, display), markup in zip(formulas, math):
        if display:
            replacements['<p>' + token + '</p>'] = '<div class="equation math-display">' + markup + '</div>'
        else:
            replacements[token] = '<span class="math-inline">' + markup + '</span>'
    return protected, replacements


def restore_math(body, replacements):
    for token, markup in replacements.items():
        if token not in body:
            raise ValueError('Formula placeholder lost during Markdown rendering: ' + escape(token))
        body = body.replace(token, markup)
    return body
