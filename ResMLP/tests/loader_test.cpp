#include "ResMLP.h"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <unistd.h>

namespace {
class TemporaryFile {
public:
    TemporaryFile()
    {
        const int fd = mkstemp(path);
        if (fd >= 0) {
            close(fd);
            created = true;
        }
    }

    ~TemporaryFile()
    {
        if (created)
            std::remove(path);
    }

    char path[32] = "/tmp/resmlp-test.XXXXXX";
    bool created = false;
};

bool fail(const char* message)
{
    std::cerr << "FAIL: " << message << std::endl;
    return false;
}

bool run(const char* weights)
{
    TemporaryFile fixture;
    if (!fixture.created)
        return fail("create temporary fixture");

    resmlp::ResMLP model;
    if (model.isLoaded() || !model.load(weights) || !model.isLoaded())
        return fail("initial load");
    if (model.load(fixture.path) || model.isLoaded())
        return fail("empty file accepted");
    if (!model.load(weights) || !model.isLoaded())
        return fail("valid reload after empty file");

    {
        std::ifstream source(weights, std::ios::binary);
        std::ofstream fixtureOut(fixture.path, std::ios::binary | std::ios::trunc);
        char prefix[64]{};
        if (!source.read(prefix, sizeof(prefix)) ||
            !fixtureOut.write(prefix, sizeof(prefix)))
            return fail("prepare truncated copy of weights");
    }
    if (model.load(fixture.path) || model.isLoaded())
        return fail("truncated file accepted");
    if (!model.load(weights) || !model.isLoaded())
        return fail("valid reload after truncated file");

    if (std::remove(fixture.path) != 0)
        return fail("remove temporary fixture");
    fixture.created = false;
    if (model.load(fixture.path) || model.isLoaded())
        return fail("missing file accepted");
    if (!model.load(weights) || !model.isLoaded())
        return fail("valid reload after missing file");

    std::cout << "PASS: ResMLP load/reload, empty, truncated and missing weights" << std::endl;
    return true;
}
}

int main(int argc, char** argv)
{
    if (argc > 2) {
        std::cerr << "Usage: resmlp_loader_test [weights-file]" << std::endl;
        return EXIT_FAILURE;
    }
    return run(argc == 2 ? argv[1] : "model/ResMLP.weights") ? EXIT_SUCCESS : EXIT_FAILURE;
}
