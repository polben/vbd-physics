#pragma once

#include <string>
#include <vector>

class Field{
public:
    Field(const std::string& typeName, const std::string& fieldName){
        this->typeName = typeName;
        this->fieldName = fieldName;

    }
    std::string typeName;
    std::string fieldName;

};

class StructDependency{
public:
    StructDependency(const std::string& typeName){
        this->type = typeName;
    }
    
    const std::string& GetTypeName() const { return type; }
    const std::vector<Field> GetFields() const { return fields; }

    void AddField(const std::string& type, const std::string& name){
        fields.push_back(Field(type, name));
    }

private:
    std::string type;
    std::vector<Field> fields;

};

class FunctionDependency{
public:
    FunctionDependency(const std::string& functionName){
        this->functionName = functionName;
    }

    const std::string& GetFunctionName() const { return functionName; }

private:
    std::string functionName;
};


struct CodeDependency{
    std::vector<StructDependency> structDependencies;
    std::vector<FunctionDependency> functionDependencies;
};