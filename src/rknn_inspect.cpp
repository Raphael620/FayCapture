#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <rknn_api.h>

namespace {

std::vector<std::uint8_t> read_file(const std::string& path) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input.is_open()) {
        throw std::runtime_error("cannot open model: " + path);
    }
    const std::streamsize size = input.tellg();
    if (size <= 0) {
        throw std::runtime_error("empty model: " + path);
    }
    input.seekg(0, std::ios::beg);
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(size));
    if (!input.read(reinterpret_cast<char*>(bytes.data()), size)) {
        throw std::runtime_error("cannot read model: " + path);
    }
    return bytes;
}

void print_attr(const char* kind, const rknn_tensor_attr& attr) {
    std::cout << kind << '[' << attr.index << "] name=" << attr.name
              << " dims=[";
    for (std::uint32_t i = 0; i < attr.n_dims; ++i) {
        if (i != 0U) std::cout << ',';
        std::cout << attr.dims[i];
    }
    std::cout << "] n_elems=" << attr.n_elems << " size=" << attr.size
              << " fmt=" << static_cast<int>(attr.fmt)
              << " type=" << static_cast<int>(attr.type)
              << " qnt=" << static_cast<int>(attr.qnt_type)
              << " zp=" << attr.zp << " scale=" << attr.scale << '\n';
}

void inspect(const std::string& path) {
    const auto model = read_file(path);
    rknn_context context = 0;
    const int init_result = rknn_init(&context, const_cast<std::uint8_t*>(model.data()),
                                      static_cast<std::uint32_t>(model.size()), 0, nullptr);
    if (init_result != RKNN_SUCC) {
        throw std::runtime_error("rknn_init failed: " + std::to_string(init_result));
    }
    try {
        rknn_sdk_version version{};
        if (rknn_query(context, RKNN_QUERY_SDK_VERSION, &version, sizeof(version)) == RKNN_SUCC) {
            std::cout << "api=" << version.api_version << " driver=" << version.drv_version << '\n';
        }
        rknn_input_output_num count{};
        const int query_result =
            rknn_query(context, RKNN_QUERY_IN_OUT_NUM, &count, sizeof(count));
        if (query_result != RKNN_SUCC) {
            throw std::runtime_error("RKNN_QUERY_IN_OUT_NUM failed: " +
                                     std::to_string(query_result));
        }
        std::cout << "model=" << path << " inputs=" << count.n_input
                  << " outputs=" << count.n_output << '\n';
        for (std::uint32_t index = 0; index < count.n_input; ++index) {
            rknn_tensor_attr attr{};
            attr.index = index;
            if (rknn_query(context, RKNN_QUERY_INPUT_ATTR, &attr, sizeof(attr)) != RKNN_SUCC) {
                throw std::runtime_error("RKNN_QUERY_INPUT_ATTR failed");
            }
            print_attr("input", attr);
        }
        for (std::uint32_t index = 0; index < count.n_output; ++index) {
            rknn_tensor_attr attr{};
            attr.index = index;
            if (rknn_query(context, RKNN_QUERY_OUTPUT_ATTR, &attr, sizeof(attr)) != RKNN_SUCC) {
                throw std::runtime_error("RKNN_QUERY_OUTPUT_ATTR failed");
            }
            print_attr("output", attr);
        }
    } catch (...) {
        (void)rknn_destroy(context);
        throw;
    }
    (void)rknn_destroy(context);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " MODEL.rknn [MODEL.rknn ...]\n";
        return 2;
    }
    try {
        for (int index = 1; index < argc; ++index) {
            inspect(argv[index]);
        }
        return 0;
    } catch (const std::exception& exception) {
        std::cerr << "Error: " << exception.what() << '\n';
        return 1;
    }
}
