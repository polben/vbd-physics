#pragma once

#include <string>
#include <vector>

class Variable{
public:
    Variable(const std::string& varType, const std::string& varName);
    Variable();

    std::string varType;
    std::string varName;

    bool IsEmpty();

};

class StructDependency{
public:
    StructDependency(const std::string& typeName);
    
    const std::string& GetTypeName() const;
    const std::vector<Variable>& GetFields() const;

    void AddField(const std::string& type, const std::string& name);

    std::string GlslCode() const;

private:
    std::string type;
    std::vector<Variable> fields;

};

class FunctionDependency{
public:
    FunctionDependency();

    const std::string& GetFunctionName() const;
    const std::vector<Variable>& GetArguments() const;
    const std::string& GetBody() const;
    const std::string& GetName() const;
    const std::string& GetQulifiedName() const;
    const Variable& GetReturnType() const;
    int GetNumParams() const;

    void SetBody(const std::string& body);
    void SetReturnType(const std::string& returnType);
    void AddArgument(const std::string& argType, const std::string& argName);
    void SetName(const std::string& name);
    void SetQualifiedName(const std::string& qualifiedName);

    std::string GlslCode() const;

private:
    std::vector<Variable> arguments;
    Variable returnType;
    std::string body;
    std::string name;
    std::string qualifiedName;
};


struct CodeDependency{
    std::vector<StructDependency> structDependencies;
    std::vector<FunctionDependency> functionDependencies;
};