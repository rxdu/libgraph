/*
 * attributes.hpp
 *
 * Created on: Aug 2025
 * Description: Named values of any type, which SearchContext and
 *              SearchVertexInfo hold for a search
 *
 * Copyright (c) 2015-2025 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_ATTRIBUTES_HPP
#define XMOTION_GRAPH_ATTRIBUTES_HPP

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <typeinfo>
#include <unordered_map>
#include <utility>
#include <vector>
#include <cstddef>

#include "graph/impl/storage_checks.hpp"

namespace xmotion {

/**
 * @brief Type-erased storage of named values
 * 
 * Provides a flexible attribute system that works with C++11.
 * Stores arbitrary typed values associated with string keys.
 */
class AttributeMap {
private:
    // Base class for type-erased storage
    struct AttributeBase {
        virtual ~AttributeBase() = default;
        virtual const std::type_info& type() const = 0;
        virtual std::unique_ptr<AttributeBase> clone() const = 0;
    };
    
    // Typed attribute storage
    template<typename T>
    struct AttributeHolder : AttributeBase {
        static_assert(storage_checks::IsAlignedWhenAllocated<T>::value,
                      "xmotion::AttributeMap: an attribute value aligned "
                      "more strictly than std::max_align_t needs aligned "
                      "allocation, which C++17 has: without it the object "
                      "would be stored misaligned. Define "
                      "XMOTION_GRAPH_ALLOCATION_IS_ALIGNED if the program's "
                      "own operator new aligns for it");
        T value;
        
        explicit AttributeHolder(const T& v) : value(v) {}
        explicit AttributeHolder(T&& v) : value(std::move(v)) {}
        
        const std::type_info& type() const override {
            return typeid(T);
        }
        
        std::unique_ptr<AttributeBase> clone() const override {
            return std::unique_ptr<AttributeBase>(new AttributeHolder<T>(value));
        }
    };
    
    std::unordered_map<std::string, std::unique_ptr<AttributeBase>> attributes_;

    // Puts a value under a name. The value exists before the map is asked
    // for the name's place, so a value that could not be made leaves no
    // name with a null pointer behind. Written as one assignment, C++11
    // lets the compiler look the name up first.
    void Store(const std::string& key, std::unique_ptr<AttributeBase> holder) {
        attributes_[key] = std::move(holder);
    }
    
public:
    AttributeMap() = default;
    
    // Deep copy constructor
    AttributeMap(const AttributeMap& other) {
        for (const auto& pair : other.attributes_) {
            Store(pair.first, pair.second->clone());
        }
    }
    
    // Copy assignment. The copy is made first, so one that runs out of
    // memory leaves this map as it was.
    AttributeMap& operator=(const AttributeMap& other) {
        if (this != &other) {
            AttributeMap copy(other);
            attributes_.swap(copy.attributes_);
        }
        return *this;
    }
    
    // Move operations
    AttributeMap(AttributeMap&&) = default;
    AttributeMap& operator=(AttributeMap&&) = default;
    
    /**
     * @brief Set an attribute value
     * @tparam T Type of the attribute value
     * @param key Attribute name
     * @param value Attribute value
     */
    template<typename T>
    void SetAttribute(const std::string& key, const T& value) {
        Store(key, std::unique_ptr<AttributeBase>(
            new AttributeHolder<T>(value)));
    }
    
    /**
     * @brief Set an attribute value from a temporary, which is moved from
     *
     * Taken only for a temporary. A named value, const or not, is copied by
     * the form above. A const temporary is stored under its type
     * without the const, the type GetAttribute() is asked for; it is
     * copied, since a const value cannot be moved from.
     */
    template<typename T,
             typename std::enable_if<!std::is_lvalue_reference<T>::value>::type* = nullptr>
    void SetAttribute(const std::string& key, T&& value) {
        Store(key, std::unique_ptr<AttributeBase>(
            new AttributeHolder<typename std::remove_cv<T>::type>(
                std::move(value))));
    }
    
    /**
     * @brief Set an attribute from a string literal or another array of
     *        characters
     *
     * The value is stored as a std::string that holds the characters before
     * the first '\0' of the array, and GetAttribute<std::string>() reads
     * it. The map keeps no pointer to the array. A `const char*` is not an
     * array: the forms above store the pointer.
     */
    template<std::size_t N>
    void SetAttribute(const std::string& key, const char (&value)[N]) {
        SetAttribute(key, std::string(value, std::find(value, value + N, '\0')));
    }

    /**
     * @brief Get an attribute value
     * @tparam T Expected type of the attribute
     * @param key Attribute name
     * @return Reference to the attribute value, valid until the key is set
     *         again or removed, or the map that holds the value is assigned
     *         to, cleared or destroyed. A move takes the value to another
     *         map.
     * @throws std::out_of_range if key doesn't exist
     * @throws std::bad_cast if type doesn't match
     */
    template<typename T>
    const T& GetAttribute(const std::string& key) const {
        auto it = attributes_.find(key);
        if (it == attributes_.end()) {
            throw std::out_of_range("Attribute '" + key + "' not found");
        }
        
        auto* holder = dynamic_cast<const AttributeHolder<T>*>(it->second.get());
        if (!holder) {
            throw std::bad_cast();
        }
        
        return holder->value;
    }
    
    /**
     * @brief Get an attribute value with default
     * @tparam T Expected type of the attribute
     * @param key Attribute name
     * @param default_value What to return if no attribute has this name, or
     *        if the attribute under this name holds another type
     * @return Attribute value or default
     */
    template<typename T>
    T GetAttributeOr(const std::string& key, const T& default_value) const {
        // No exception on this path: a strategy may read an attribute that
        // is not set yet for every vertex a search meets.
        auto it = attributes_.find(key);
        if (it == attributes_.end()) {
            return default_value;
        }
        auto* holder = dynamic_cast<const AttributeHolder<T>*>(it->second.get());
        return holder ? holder->value : default_value;
    }
    
    /**
     * @brief Check if an attribute exists
     * @param key Attribute name
     * @return true if attribute exists
     */
    bool HasAttribute(const std::string& key) const {
        return attributes_.find(key) != attributes_.end();
    }
    
    /**
     * @brief Remove an attribute
     * @param key Attribute name
     * @return true if attribute was removed, false if it didn't exist
     */
    bool RemoveAttribute(const std::string& key) {
        return attributes_.erase(key) > 0;
    }
    
    /**
     * @brief Clear all attributes
     */
    void ClearAttributes() {
        attributes_.clear();
    }
    
    /**
     * @brief Get the number of attributes
     * @return Number of stored attributes
     */
    size_t AttributeCount() const {
        return attributes_.size();
    }
    
    /**
     * @brief Check if there are no attributes
     * @return true if no attributes are stored
     */
    bool IsEmpty() const {
        return attributes_.empty();
    }
    
    /**
     * @brief Get all attribute keys
     * @return Vector of attribute keys
     */
    std::vector<std::string> GetAttributeKeys() const {
        std::vector<std::string> keys;
        keys.reserve(attributes_.size());
        for (const auto& pair : attributes_) {
            keys.push_back(pair.first);
        }
        return keys;
    }
};

} // namespace xmotion

#endif  // XMOTION_GRAPH_ATTRIBUTES_HPP
