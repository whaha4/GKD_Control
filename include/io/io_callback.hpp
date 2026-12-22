//
// Created by rhine on 3/11/24.
//
#pragma once

#include "functional"
#include "map"
#include "mutex"
#include "vector"

namespace IO {

    /** callback base define **/
    /**
     * Callback实现的基类，用于存储多种不同的Callback类型
     * @tparam Args 需要的类型
     */
    template<typename ...Args>
    class CallbackBase;

    // 同一种数据包允许挂多个订阅者：hero 的 yaw/pitch 两个 IMU 共用
    // /dev/IMU_HERO、同一种 ReceivePacket_IMU，二者都需要收到回调。
    // 旧实现每种类型只存一个 std::function，后注册的会覆盖先注册的。
    // mutex 只保护注册与分发（注册仅发生在初始化阶段）。
    template<typename Head, typename ...Args>
    class CallbackBase<Head, Args...> : public CallbackBase<Args...> {
       public:
        std::vector<std::function<void(const Head &)>> callback_list;
        std::mutex callback_mutex;
    };

    template<typename Head>
    class CallbackBase<Head> {
       public:
        std::vector<std::function<void(const Head &)>> callback_list;
        std::mutex callback_mutex;
    };

    /** callback element define **/
    /**
     * 辅助类，用于取出CallbackBase中，Idx类对应的父类
     * @tparam Idx 需要取出的父类所对应的类型
     * @tparam T 从这个CallbackBase取出
     */
    template<typename Idx, typename T>
    struct CallbackElement;

    template<typename Idx, typename Head, typename ...Tail>
    struct CallbackElement<Idx, CallbackBase<Head, Tail...>> : CallbackElement<Idx, CallbackBase<Tail...>> {
        using Inherited = CallbackElement<Idx, CallbackBase<Tail...>>;
        using ListType = typename Inherited::ListType;
    };

    template<typename Idx, typename ...Tail>
    struct CallbackElement<Idx, CallbackBase<Idx, Tail...>> {
        using ListType = CallbackBase<Idx, Tail...>;
    };

    /** callback define **/
    /**
     * 用于需要被HardwareManager管理的类继承，使其可以使用Callback，支持多种类型
     * @tparam Args 需要callback的类型
     */
    template<typename ...Args>
    class Callback;

    template<typename Head, typename Sec, typename ...Args>
    class Callback<Head, Sec, Args...> {
       public:
        template<typename T>
        void register_callback(const std::function<void(const T &)> &fun) {
            auto &slot = (ListType<T> &) callback_set;
            std::lock_guard<std::mutex> lock(slot.callback_mutex);
            slot.callback_list.push_back(fun);
        }

       protected:
        template<typename T>
        void callback(const T &val) {
            auto &slot = (ListType<T> &) callback_set;
            std::lock_guard<std::mutex> lock(slot.callback_mutex);
            for (auto &fun : slot.callback_list) {
                if (fun) {
                    fun(val);
                }
            }
        }

       private:
        using BaseType = CallbackBase<Head, Sec, Args...>;
        BaseType callback_set;
        template<typename Idx>
        using ListType = typename CallbackElement<Idx, BaseType>::ListType;

    };

    template<typename Head>
    class Callback<Head> {
       public:
        template<class T>
        void register_callback(const std::function<void(const T &)> &fun) {
            std::lock_guard<std::mutex> lock(callback_mutex);
            callback_list.emplace_back(fun);
        }

        void register_callback(const std::function<void(const Head &)> &fun) {
            std::lock_guard<std::mutex> lock(callback_mutex);
            callback_list.push_back(fun);
        }

       protected:
        void callback(const Head &val) {
            std::lock_guard<std::mutex> lock(callback_mutex);
            for (auto &fun : callback_list) {
                if (fun) {
                    fun(val);
                }
            }
        }

       private:
        std::vector<std::function<void(const Head &)>> callback_list;
        std::mutex callback_mutex;
    };

    /** callback key define**/
    template<typename Key, typename ...Args>
    class Callback_key {
       public:
        void callback_key(const Key &key, const Args &... args) {
            if (callback_map.count(key)) {
                callback_map[key](args...);
            }
        }

        void register_callback_key(const Key &key, const std::function<void(const Args &...)> &fun) {
            callback_map[key] = fun;
        }

       private:
        std::map<Key, std::function<void(const Args &...)>> callback_map;
    };

}  // namespace Hardware
