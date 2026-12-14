#include "GL.h"

namespace gl {
#define GL_DEFINE(ret, name, args) PFN_##name name = nullptr;
GL_FUNCS(GL_DEFINE)
#undef GL_DEFINE

const char* load(LoaderFn loader) {
#define GL_LOAD(ret, name, args)                                        \
    name = reinterpret_cast<PFN_##name>(loader("gl" #name));            \
    if (!name) return "gl" #name;
    GL_FUNCS(GL_LOAD)
#undef GL_LOAD
    return nullptr;
}
}  // namespace gl
