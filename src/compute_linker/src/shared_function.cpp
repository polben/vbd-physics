#include "shared_function.h"
#include <stdexcept>

namespace
{
    std::string Trim(const std::string& str)
    {
        const size_t first = str.find_first_not_of(" \t\r\n");

        if (first == std::string::npos)
            return "";

        const size_t last = str.find_last_not_of(" \t\r\n");

        return str.substr(first, last - first + 1);
    }

    std::vector<std::string> SplitParameters(const std::string& str)
    {
        std::vector<std::string> result;

        size_t start = 0;
        int depth = 0;

        for (size_t i = 0; i < str.size(); ++i)
        {
            char c = str[i];

            if (c == '<' || c == '(' || c == '[')
            {
                ++depth;
            }
            else if (c == '>' || c == ')' || c == ']')
            {
                --depth;
            }
            else if (c == ',' && depth == 0)
            {
                result.push_back(
                    Trim(str.substr(start, i - start))
                );

                start = i + 1;
            }
        }

        // Last parameter
        std::string last = Trim(str.substr(start));

        if (!last.empty())
            result.push_back(last);

        return result;
    }
}

void SharedFunction::Parse(const std::string& rawFunction)
{
    const size_t openParen = rawFunction.find('(');

    if (openParen == std::string::npos)
        throw std::runtime_error("Invalid function: missing '('");

    std::string signature = Trim(
        rawFunction.substr(0, openParen)
    );

    const size_t nameStart = signature.find_last_of(" \t");

    if (nameStart == std::string::npos)
        throw std::runtime_error("Invalid function: missing name");

    name = signature.substr(nameStart + 1);
    ret = Trim(signature.substr(0, nameStart));

    // Remove static keyword
    if (ret.rfind("static ", 0) == 0)
    {
        ret = Trim(ret.substr(7));
    }

    // Find closing ')'
    int depth = 0;
    size_t closeParen = std::string::npos;

    for (size_t i = openParen; i < rawFunction.size(); ++i)
    {
        if (rawFunction[i] == '(')
            ++depth;

        else if (rawFunction[i] == ')')
        {
            --depth;

            if (depth == 0)
            {
                closeParen = i;
                break;
            }
        }
    }

    if (closeParen == std::string::npos)
        throw std::runtime_error("Invalid function: missing ')'");

    // Parse parameters
    std::string parameterString = rawFunction.substr(
        openParen + 1,
        closeParen - openParen - 1
    );

    for (const std::string& parameter : SplitParameters(parameterString))
    {
        std::string p = Trim(parameter);

        size_t separator = p.find_last_of(" \t");

        if (separator == std::string::npos)
            throw std::runtime_error("Invalid parameter: " + p);

        std::string type = Trim(p.substr(0, separator));
        std::string name = Trim(p.substr(separator + 1));

        parameterTypes.push_back(type);
        parameterNames.push_back(name);
    }

    // Body
    const size_t openBrace = rawFunction.find('{', closeParen);

    if (openBrace == std::string::npos)
        throw std::runtime_error("Invalid function: missing '{'");

    depth = 0;
    size_t closeBrace = std::string::npos;

    for (size_t i = openBrace; i < rawFunction.size(); ++i)
    {
        if (rawFunction[i] == '{')
            ++depth;

        else if (rawFunction[i] == '}')
        {
            --depth;

            if (depth == 0)
            {
                closeBrace = i;
                break;
            }
        }
    }

    if (closeBrace == std::string::npos)
        throw std::runtime_error("Invalid function: missing '}'");

    body = Trim(
        rawFunction.substr(
            openBrace + 1,
            closeBrace - openBrace - 1
        )
    );
}

std::string SharedFunction::GetFunction() const
{
    std::string result;

    result += ret;
    result += " ";
    result += name;
    result += "(";

    for (size_t i = 0; i < parameterTypes.size(); ++i)
    {
        if (i > 0)
            result += ", ";

        result += parameterTypes[i];
        result += " ";
        result += parameterNames[i];
    }

    result += "){\n";
    result += body;
    result += "\n}\n";

    return result;
}

SharedFunction::SharedFunction(const std::string& rawFunction)
{
    Parse(rawFunction);
}

const std::string& SharedFunction::Name() const
{
    return name;
}

const std::string& SharedFunction::ReturnType() const
{
    return ret;
}

const std::vector<std::string>& SharedFunction::ParameterTypes() const
{
    return parameterTypes;
}

const std::vector<std::string>& SharedFunction::ParameterNames() const
{
    return parameterNames;
}

const std::string& SharedFunction::Body() const
{
    return body;
}