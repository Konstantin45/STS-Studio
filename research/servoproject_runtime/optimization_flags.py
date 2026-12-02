"""Bounded strict-FP compiler comparison; no algorithm/protection options."""
VARIANTS={
    'oz':('-Oz',),
    'os':('-Os',),
    'o2':('-O2',),
    'oz-one':('-Oz','-flto-partition=one'),
    'oz-release':('-Oz','-DNDEBUG','-fno-unwind-tables','-fno-asynchronous-unwind-tables'),
    'oz-release-one':('-Oz','-DNDEBUG','-fno-unwind-tables','-fno-asynchronous-unwind-tables',
                      '-flto-partition=one','-fno-use-cxa-atexit'),
}

def apply(flags,variant):
    if variant is None:return list(flags)
    additions=VARIANTS[variant]
    # A recorded command has one optimization level, not conflicting -O flags.
    result=[f for f in flags if not f.startswith('-O')]
    result.extend(f for f in additions if f not in result)
    return result

def c_flags(flags):
    return [f for f in flags if f not in ('-std=c++11','-fno-rtti',
            '-fno-threadsafe-statics','-fno-use-cxa-atexit')]


def compact_memory_flags(flags):
    # Byte loops stay out of LTO and must not be rewritten into libc calls.
    return [f for f in c_flags(flags) if not f.startswith('-O') and f!='-flto']+[
        '-Os','-fno-lto','-fno-builtin','-fno-tree-loop-distribute-patterns']
