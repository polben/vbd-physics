#pragma once

#include <string>
#include <vector>

class SharedFunction
{
public:
    explicit SharedFunction(const std::string& rawFunction);

    const std::string& Name() const;
    const std::string& ReturnType() const;

    const std::vector<std::string>& ParameterTypes() const;
    const std::vector<std::string>& ParameterNames() const;
    std::string GetFunction() const;
    const std::string& Body() const;

private:
    void Parse(const std::string& rawFunction);

    std::string ret;
    std::string name;

    std::vector<std::string> parameterTypes;
    std::vector<std::string> parameterNames;

    std::string body;
};