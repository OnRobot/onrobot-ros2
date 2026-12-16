"""Build the onrobot_gripper_description package documentation."""

extensions = ['myst_parser']
project = 'OnRobot gripper descriptions'
author = 'OnRobot'
html_logo = '_static/onrobot-logo.png'
html_static_path = ['_static']
html_css_files = ['onrobot.css']

exclude_patterns = [
    '__readme_include.rst',
    'standard_docs/**',
    'standards.rst',
    'user_docs/**',
    'user_docs.rst',
]


def _resolve_readme_guides(app, doctree):
    """Keep README links local when rosdoc2 places doc/ pages beside index."""
    from sphinx import addnodes

    for ref in doctree.findall(addnodes.pending_xref):
        target = ref.get('reftarget')
        if target in ('doc/tool_configuration.md', 'doc/quick_changer.md'):
            ref['refdomain'], ref['reftype'], ref['reftarget'] = 'std', 'doc', target[4:-3]


def setup(app):
    app.connect('doctree-read', _resolve_readme_guides)
