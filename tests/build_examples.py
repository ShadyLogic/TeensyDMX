Import("env")

env.Append(CPPPATH=["$PROJECT_DIR/src"])
env.BuildSources(
    "$BUILD_DIR/rdm-example", "$PROJECT_DIR/tests",
    src_filter=["+<compile_examples.cpp>"],
)
