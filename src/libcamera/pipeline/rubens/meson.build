# SPDX-License-Identifier: CC0-1.0
if 'xaga' in pipelines
    error('Select one MT6895 handler per build (shared CCD session)')
endif

# Reuse the descriptor tables, scaler helpers and CQ writer.
includes += include_directories('../xaga/composer')

rubens_denoise_spv = custom_target('rubens-denoise-spv',
    input: ['shaders/denoise.comp', 'shaders/tone.comp'],
    output: 'denoise_spv.h',
    depend_files: ['shaders/history.glsl', 'shaders/denoise_y.glsl', 'shaders/denoise_uv.glsl'],
    command: [find_program('python3'), files('shaders/gen_spv_header.py'), '@OUTPUT@', '@INPUT@'],
)

libcamera_internal_sources += files([
    'rubens.cpp',
    'rubens_composer.c',
    'controls.cpp',
    'denoise.cpp',
    'denoise_npu.cpp',
    'denoise_vk.cpp',
    'phase.cpp',
    'geometry.c',
    '../xaga/composer/cq.c',
])
libcamera_internal_sources += rubens_denoise_spv
