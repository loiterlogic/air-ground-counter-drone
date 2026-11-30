// Compatibility shim: Micro-XRCE-DDS-Agent v2.4.2 with fmt >= 9.
//
// Agent v2.4.2 relies on the implicit "formattable via operator<<" support that
// the bundled fmt 8 (shipped with spdlog 1.9.2) exposed through
// spdlog/fmt/ostr.h. fmt 9.1 removed that implicit formatter, so the
// endpoint/address types logged with "{}" no longer compile when the agent is
// built against a system spdlog/fmt (Ubuntu 24.04 ships spdlog 1.12 / fmt 9.1).
//
// This header re-adds an explicit specialisation for every such type, streaming
// through the operator<< the agent already defines. It is force-included with
// -include so it is visible in every translation unit before first use.

#ifndef AGC_FMT_COMPAT_HPP_
#define AGC_FMT_COMPAT_HPP_

#include <sstream>
#include <string>

#include <fmt/format.h>

#include <uxr/agent/types/XRCETypes.hpp>
#include <uxr/agent/transport/endpoint/IPv4EndPoint.hpp>
#include <uxr/agent/transport/endpoint/IPv6EndPoint.hpp>
#include <uxr/agent/transport/endpoint/SerialEndPoint.hpp>
#include <uxr/agent/transport/endpoint/CanEndPoint.hpp>
#include <uxr/agent/transport/endpoint/MultiSerialEndPoint.hpp>
#include <uxr/agent/transport/endpoint/CustomEndPoint.hpp>

#include <fastdds/rtps/common/EntityId_t.hpp>
#include <fastdds/rtps/common/GuidPrefix_t.hpp>

namespace agc_fmt_compat
{

template <typename T>
struct ostream_formatter : fmt::formatter<std::string>
{
    template <typename FormatContext>
    auto format(
            const T& value,
            FormatContext& ctx) const -> decltype(ctx.out())
    {
        std::ostringstream os;
        os << value;
        const std::string text = os.str();
        return fmt::formatter<std::string>::format(text, ctx);
    }
};

} // namespace agc_fmt_compat

#define AGC_FMT_OSTREAM_FORMATTER(TYPE) \
    template <> \
    struct fmt::formatter<TYPE> : agc_fmt_compat::ostream_formatter<TYPE> \
    { \
    }

AGC_FMT_OSTREAM_FORMATTER(eprosima::uxr::IPv4EndPoint);
AGC_FMT_OSTREAM_FORMATTER(eprosima::uxr::IPv6EndPoint);
AGC_FMT_OSTREAM_FORMATTER(eprosima::uxr::SerialEndPoint);
AGC_FMT_OSTREAM_FORMATTER(eprosima::uxr::CanEndPoint);
AGC_FMT_OSTREAM_FORMATTER(eprosima::uxr::MultiSerialEndPoint);
AGC_FMT_OSTREAM_FORMATTER(eprosima::uxr::CustomEndPoint);
AGC_FMT_OSTREAM_FORMATTER(dds::xrce::TransportAddress);
AGC_FMT_OSTREAM_FORMATTER(eprosima::fastrtps::rtps::EntityId_t);
AGC_FMT_OSTREAM_FORMATTER(eprosima::fastrtps::rtps::GuidPrefix_t);

#undef AGC_FMT_OSTREAM_FORMATTER

#endif // AGC_FMT_COMPAT_HPP_
