"""Offline Sphinx/rosdoc2 configuration."""
extensions = ['myst_parser']
project = 'OnRobot RG2-FT control and sensors'
author = 'OnRobot'
exclude_patterns = ['__readme_include.rst', 'standard_docs/**', 'user_docs/**', 'user_docs.rst', 'standards.rst']
rosdoc2_settings = {
    'enable_intersphinx': False,
    'automatically_extend_intersphinx_mapping': False,
}
