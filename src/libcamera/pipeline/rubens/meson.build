# SPDX-License-Identifier: CC0-1.0
if 'xaga' in pipelines
    error('Select one MT6895 handler per build (shared CCD session)')
endif

# Reuse the descriptor tables, scaler helpers and CQ writer.
includes += include_directories('../xaga/composer')
libcamera_internal_sources += files([
    'rubens.cpp',
    'rubens_composer.c',
    'controls.cpp',
    'phase.cpp',
    'geometry.c',
    '../xaga/composer/cq.c',
])
