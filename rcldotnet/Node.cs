/* Copyright 2016-2018 Esteve Fernandez <esteve@apache.org>
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using rcl_interfaces.msg;
using ROS2.Utils;

namespace ROS2
{
    internal static class NodeDelegates
    {
        private static readonly DllLoadUtils _dllLoadUtils;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLCreatePublisherHandleType(
            ref SafePublisherHandle publisherHandle, SafeNodeHandle nodeHandle, [MarshalAs(UnmanagedType.LPStr)] string nodeName, IntPtr typesupportHandle, SafeQosProfileHandle qosProfileHandle);

        internal static NativeRCLCreatePublisherHandleType native_rcl_create_publisher_handle = null;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLDestroyPublisherHandleType(
            IntPtr publisherHandle, SafeNodeHandle nodeHandle);

        internal static NativeRCLDestroyPublisherHandleType native_rcl_destroy_publisher_handle = null;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLCreateSubscriptionHandleType(
            ref SafeSubscriptionHandle subscriptionHandle, SafeNodeHandle nodeHandle, [MarshalAs(UnmanagedType.LPStr)] string nodeName, IntPtr typesupportHandle, SafeQosProfileHandle qosProfileHandle);

        internal static NativeRCLCreateSubscriptionHandleType native_rcl_create_subscription_handle = null;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLDestroySubscriptionHandleType(
            IntPtr subscriptionHandle, SafeNodeHandle nodeHandle);

        internal static NativeRCLDestroySubscriptionHandleType native_rcl_destroy_subscription_handle = null;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLCreateServiceHandleType(
            ref SafeServiceHandle serviceHandle, SafeNodeHandle nodeHandle, [MarshalAs(UnmanagedType.LPStr)] string serviceName, IntPtr typesupportHandle);

        internal static NativeRCLCreateServiceHandleType native_rcl_create_service_handle = null;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLDestroyServiceHandleType(
            IntPtr serviceHandle, SafeNodeHandle nodeHandle);

        internal static NativeRCLDestroyServiceHandleType native_rcl_destroy_service_handle = null;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLCreateClientHandleType(
            ref SafeClientHandle clientHandle, SafeNodeHandle nodeHandle, [MarshalAs(UnmanagedType.LPStr)] string serviceName, IntPtr typesupportHandle);

        internal static NativeRCLCreateClientHandleType native_rcl_create_client_handle = null;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLDestroyClientHandleType(
            IntPtr clientHandle, SafeNodeHandle nodeHandle);

        internal static NativeRCLDestroyClientHandleType native_rcl_destroy_client_handle = null;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLActionCreateClientHandleType(
            ref SafeActionClientHandle actionClientHandle, SafeNodeHandle nodeHandle, [MarshalAs(UnmanagedType.LPStr)] string actionName, IntPtr typesupportHandle);

        internal static NativeRCLActionCreateClientHandleType native_rcl_action_create_client_handle = null;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLActionDestroyClientHandleType(
            IntPtr actionClientHandle, SafeNodeHandle nodeHandle);

        internal static NativeRCLActionDestroyClientHandleType native_rcl_action_destroy_client_handle = null;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLActionCreateServerHandleType(
            ref SafeActionServerHandle actionServerHandle, SafeNodeHandle nodeHandle, SafeClockHandle clockHandle, [MarshalAs(UnmanagedType.LPStr)] string actionName, IntPtr typesupportHandle);

        internal static NativeRCLActionCreateServerHandleType native_rcl_action_create_server_handle = null;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        internal delegate RCLRet NativeRCLActionDestroyServerHandleType(
            IntPtr actionServerHandle, SafeNodeHandle nodeHandle);

        internal static NativeRCLActionDestroyServerHandleType native_rcl_action_destroy_server_handle = null;

        internal static RCLdotnetDelegates.NativeRCLGetStringType native_rcl_node_get_name_handle = null;

        internal static RCLdotnetDelegates.NativeRCLGetStringType native_rcl_node_get_namespace_handle = null;

        internal static RCLdotnetDelegates.NativeRCLGetStringType native_rcl_node_get_fully_qualified_name_handle = null;

        static NodeDelegates()
        {
            _dllLoadUtils = DllLoadUtilsFactory.GetDllLoadUtils();
            IntPtr nativeLibrary = _dllLoadUtils.LoadLibrary("rcldotnet");

            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_create_publisher_handle), out native_rcl_create_publisher_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_destroy_publisher_handle), out native_rcl_destroy_publisher_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_create_subscription_handle), out native_rcl_create_subscription_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_destroy_subscription_handle), out native_rcl_destroy_subscription_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_create_service_handle), out native_rcl_create_service_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_destroy_service_handle), out native_rcl_destroy_service_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_create_client_handle), out native_rcl_create_client_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_destroy_client_handle), out native_rcl_destroy_client_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_action_create_client_handle), out native_rcl_action_create_client_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_action_destroy_client_handle), out native_rcl_action_destroy_client_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_action_create_server_handle), out native_rcl_action_create_server_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_action_destroy_server_handle), out native_rcl_action_destroy_server_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_node_get_name_handle), out native_rcl_node_get_name_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_node_get_namespace_handle), out native_rcl_node_get_namespace_handle);
            _dllLoadUtils.RegisterNativeFunction(nativeLibrary, nameof(native_rcl_node_get_fully_qualified_name_handle), out native_rcl_node_get_fully_qualified_name_handle);
        }
    }

    public sealed class Node
    {
        private const string ParameterNameSimulatedTime = "use_sim_time";

        private readonly Clock _clock;

        private readonly IList<Subscription> _subscriptions;

        private readonly IList<Service> _services;

        private readonly IList<Client> _clients;

        private readonly IList<GuardCondition> _guardConditions;

        private readonly IList<ActionClient> _actionClients;

        private readonly IList<ActionServer> _actionServers;

        private readonly IList<Timer> _timers;

        private readonly ParameterHandler _parameterHandler;

        internal Node(SafeNodeHandle handle)
        {
            Handle = handle;

            _clock = RCLdotnet.CreateClock();

            _subscriptions = new List<Subscription>();
            _services = new List<Service>();
            _clients = new List<Client>();
            _guardConditions = new List<GuardCondition>();
            _actionClients = new List<ActionClient>();
            _actionServers = new List<ActionServer>();
            _timers = new List<Timer>();

            _parameterHandler = new ParameterHandler(this);
            _parameterHandler.AddPostSetParametersCallback(OnSetParameters);
            _parameterHandler.DeclareParameter(ParameterNameSimulatedTime, false);
        }

        public string Name => RCLdotnet.GetStringFromNativeDelegate(NodeDelegates.native_rcl_node_get_name_handle, Handle);

        public string Namespace => RCLdotnet.GetStringFromNativeDelegate(NodeDelegates.native_rcl_node_get_namespace_handle, Handle);

        public string FullyQualifiedName => RCLdotnet.GetStringFromNativeDelegate(NodeDelegates.native_rcl_node_get_fully_qualified_name_handle, Handle);

        public Clock Clock => _clock;

        public IList<Subscription> Subscriptions => _subscriptions;

        // TODO: (sh) wrap in readonly collection
        // TODO: (sh) Add posibility to remove Subscriptions/Services/Clients from Node (if this is a thing in ROS)
        //       Now there is no Api to remove these Objects, and there is a strong reference from these fileds to them so they dont't get collected.
        public IList<Service> Services => _services;

        public IList<Client> Clients => _clients;

        public IList<GuardCondition> GuardConditions => _guardConditions;

        public IList<ActionClient> ActionClients => _actionClients;

        public IList<ActionServer> ActionServers => _actionServers;

        public IList<Timer> Timers => _timers;

        // Node does intentionaly (for now) not implement IDisposable as this
        // needs some extra consideration how the type works after its
        // internal handle is disposed.
        // By relying on the GC/Finalizer of SafeHandle the handle only gets
        // Disposed if the node is not live anymore.
        internal SafeNodeHandle Handle { get; }

        private Subscription<rosgraph_msgs.msg.Clock> ClockSubscription { get; set; }

        private void OnSetParameters(IReadOnlyList<ParameterRecord> parameters)
        {
            ParameterRecord simulatedTimeParameter = parameters.FirstOrDefault(parameter => parameter.Name == ParameterNameSimulatedTime);
            if (simulatedTimeParameter == null) return;
            if (!simulatedTimeParameter.TryGetBool(out bool useSimulatedTime))
            {
                return;
            }

            // Update clock setup if applicable.
            bool subscribedToClock = ClockSubscription != null;
            if (useSimulatedTime == subscribedToClock) return;

            if (useSimulatedTime)
            {
                ClockSubscription = CreateSubscription<rosgraph_msgs.msg.Clock>("/clock", OnClockMessage, QosProfile.ClockProfile);
                _clock.EnableRosTimeOverride();
            }
            else
            {
                DestroySubscription(ClockSubscription);
                ClockSubscription = null;
                _clock.DisableRosTimeOverride();
            }
        }

        private void OnClockMessage(rosgraph_msgs.msg.Clock message)
        {
            _clock.SetRosTimeOverride(TimePoint.FromMsg(message.Clock_).nanoseconds);
        }

        public Publisher<T> CreatePublisher<T>(string topic, QosProfile qosProfile = null) where T : IRosMessage
        {
            if (qosProfile != null)
            {
                using (SafeQosProfileHandle qosProfileHandle = QosProfile.CreateQosProfileHandle())
                {
                    QosProfile.WriteToQosProfileHandle(qosProfile, qosProfileHandle);
                    return CreatePublisherInner<T>(topic, qosProfileHandle);
                }
            }
            else
            {
                return CreatePublisherInner<T>(topic, SafeQosProfileHandle.Null);
            }
        }

        private Publisher<T> CreatePublisherInner<T>(string topic, SafeQosProfileHandle qosProfileHandle) where T : IRosMessage
        {
            IntPtr typeSupport = MessageStaticMemberCache<T>.GetTypeSupport();

            var publisherHandle = new SafePublisherHandle();
            RCLRet ret = NodeDelegates.native_rcl_create_publisher_handle(ref publisherHandle, Handle, topic, typeSupport, qosProfileHandle);
            publisherHandle.SetParent(Handle);
            if (ret != RCLRet.Ok)
            {
                publisherHandle.Dispose();
                throw RCLExceptionHelper.CreateFromReturnValue(ret, $"{nameof(NodeDelegates.native_rcl_create_publisher_handle)}() failed.");
            }

            // TODO: (sh) Add topic as propety to Publisher.
            Publisher<T> publisher = new Publisher<T>(publisherHandle);
            return publisher;
        }

        public Subscription<T> CreateSubscription<T>(string topic, Action<T> callback, QosProfile qosProfile = null) where T : IRosMessage, new()
        {
            if (qosProfile != null)
            {
                using (SafeQosProfileHandle qosProfileHandle = QosProfile.CreateQosProfileHandle())
                {
                    QosProfile.WriteToQosProfileHandle(qosProfile, qosProfileHandle);
                    return CreateSubscriptionInner(topic, callback, qosProfileHandle);
                }
            }
            else
            {
                return CreateSubscriptionInner(topic, callback, SafeQosProfileHandle.Null);
            }
        }

        private Subscription<T> CreateSubscriptionInner<T>(string topic, Action<T> callback, SafeQosProfileHandle qosProfileHandle) where T : IRosMessage, new()
        {
            IntPtr typeSupport = MessageStaticMemberCache<T>.GetTypeSupport();

            var subscriptionHandle = new SafeSubscriptionHandle();
            RCLRet ret = NodeDelegates.native_rcl_create_subscription_handle(ref subscriptionHandle, Handle, topic, typeSupport, qosProfileHandle);
            subscriptionHandle.SetParent(Handle);
            if (ret != RCLRet.Ok)
            {
                subscriptionHandle.Dispose();
                throw RCLExceptionHelper.CreateFromReturnValue(ret, $"{nameof(NodeDelegates.native_rcl_create_subscription_handle)}() failed.");
            }

            // TODO: (sh) Add topic as propety to Subscription.
            Subscription<T> subscription = new Subscription<T>(subscriptionHandle, callback);
            _subscriptions.Add(subscription);
            return subscription;
        }

        internal bool DestroySubscription(Subscription subscription)
        {
            if (!_subscriptions.Contains(subscription)) return false;

            _subscriptions.Remove(subscription);
            subscription.Handle.Dispose();
            return true;
        }

        public Service<TService, TRequest, TResponse> CreateService<TService, TRequest, TResponse>(string serviceName, Action<TRequest, TResponse> callback)
            where TService : IRosServiceDefinition<TRequest, TResponse>
            where TRequest : IRosMessage, new()
            where TResponse : IRosMessage, new()
        {
            IntPtr typeSupport = ServiceDefinitionStaticMemberCache<TService, TRequest, TResponse>.GetTypeSupport();

            var serviceHandle = new SafeServiceHandle();
            RCLRet ret = NodeDelegates.native_rcl_create_service_handle(ref serviceHandle, Handle, serviceName, typeSupport);
            serviceHandle.SetParent(Handle);
            if (ret != RCLRet.Ok)
            {
                serviceHandle.Dispose();
                throw RCLExceptionHelper.CreateFromReturnValue(ret, $"{nameof(NodeDelegates.native_rcl_create_service_handle)}() failed.");
            }

            // TODO: (sh) Add serviceName to Service.
            var service = new Service<TService, TRequest, TResponse>(serviceHandle, callback);
            _services.Add(service);
            return service;
        }

        public Client<TService, TRequest, TResponse> CreateClient<TService, TRequest, TResponse>(string serviceName)
            where TService : IRosServiceDefinition<TRequest, TResponse>
            where TRequest : IRosMessage, new()
            where TResponse : IRosMessage, new()
        {
            IntPtr typeSupport = ServiceDefinitionStaticMemberCache<TService, TRequest, TResponse>.GetTypeSupport();

            var clientHandle = new SafeClientHandle();
            RCLRet ret = NodeDelegates.native_rcl_create_client_handle(ref clientHandle, Handle, serviceName, typeSupport);
            clientHandle.SetParent(Handle);
            if (ret != RCLRet.Ok)
            {
                clientHandle.Dispose();
                throw RCLExceptionHelper.CreateFromReturnValue(ret, $"{nameof(NodeDelegates.native_rcl_create_client_handle)}() failed.");
            }

            // TODO: (sh) Add serviceName to Client.
            var client = new Client<TService, TRequest, TResponse>(clientHandle, this);
            _clients.Add(client);
            return client;
        }

        public Timer CreateTimer(TimeSpan period, Action<TimeSpan> callback)
        {
            Timer timer = new Timer(Clock, period, callback);
            _timers.Add(timer);
            return timer;
        }

        internal bool DestroyTimer(Timer timer)
        {
            if (!_timers.Contains(timer)) return false;

            _timers.Remove(timer);
            timer.Handle.Dispose();
            return true;
        }

        public GuardCondition CreateGuardCondition(Action callback)
        {
            var guardConditionHandle = new SafeGuardConditionHandle();
            RCLRet ret = RCLdotnetDelegates.native_rcl_create_guard_condition_handle(ref guardConditionHandle);
            if (ret != RCLRet.Ok)
            {
                guardConditionHandle.Dispose();
                throw RCLExceptionHelper.CreateFromReturnValue(ret, $"{nameof(RCLdotnetDelegates.native_rcl_create_guard_condition_handle)}() failed.");
            }

            var guardCondition = new GuardCondition(guardConditionHandle, callback);
            _guardConditions.Add(guardCondition);
            return guardCondition;
        }

        public ActionClient<TAction, TGoal, TResult, TFeedback> CreateActionClient<TAction, TGoal, TResult, TFeedback>(string actionName)
            where TAction : IRosActionDefinition<TGoal, TResult, TFeedback>
            where TGoal : IRosMessage, new()
            where TResult : IRosMessage, new()
            where TFeedback : IRosMessage, new()
        {
            IntPtr typeSupport = ActionDefinitionStaticMemberCache<TAction, TGoal, TResult, TFeedback>.GetTypeSupport();

            var actionClientHandle = new SafeActionClientHandle();
            RCLRet ret = NodeDelegates.native_rcl_action_create_client_handle(ref actionClientHandle, Handle, actionName, typeSupport);
            actionClientHandle.SetParent(Handle);
            if (ret != RCLRet.Ok)
            {
                actionClientHandle.Dispose();
                throw RCLExceptionHelper.CreateFromReturnValue(ret, $"{nameof(NodeDelegates.native_rcl_action_create_client_handle)}() failed.");
            }

            // TODO: (sh) Add actionName to ActionClient.
            var actionClient = new ActionClient<TAction, TGoal, TResult, TFeedback>(actionClientHandle, this);
            _actionClients.Add(actionClient);
            return actionClient;
        }

        // TODO: (sh) Make acceptedCallback an async callback? Add as overload? (`Func<GoalHandle, Task>`)
        // TODO: (sh) Make acceptedCallback an async callback which returns the `TResult` (`Func<GoalHandle, Task<TResult>>`)?
        //      Add as overload?
        //      In that case this would be more or less an `executeCallback` from `rclpy`.
        public ActionServer<TAction, TGoal, TResult, TFeedback> CreateActionServer<TAction, TGoal, TResult, TFeedback>(
            string actionName,
            Action<ActionServerGoalHandle<TAction, TGoal, TResult, TFeedback>> acceptedCallback,
            // This has an additional `goalId` parameter compared to `rclpy`.
            Func<Guid, TGoal, GoalResponse> goalCallback = null,
            Func<ActionServerGoalHandle<TAction, TGoal, TResult, TFeedback>, CancelResponse> cancelCallback = null
        )
            where TAction : IRosActionDefinition<TGoal, TResult, TFeedback>
            where TGoal : IRosMessage, new()
            where TResult : IRosMessage, new()
            where TFeedback : IRosMessage, new()
        {
            if (goalCallback == null)
            {
                goalCallback = DefaultGoalCallback;
            }

            if (cancelCallback == null)
            {
                cancelCallback = DefaultCancelCallback;
            }

            IntPtr typeSupport = ActionDefinitionStaticMemberCache<TAction, TGoal, TResult, TFeedback>.GetTypeSupport();

            var actionServerHandle = new SafeActionServerHandle();
            RCLRet ret = NodeDelegates.native_rcl_action_create_server_handle(ref actionServerHandle, Handle, _clock.Handle, actionName, typeSupport);
            actionServerHandle.SetParent(Handle);
            if (ret != RCLRet.Ok)
            {
                actionServerHandle.Dispose();
                throw RCLExceptionHelper.CreateFromReturnValue(ret, $"{nameof(NodeDelegates.native_rcl_action_create_server_handle)}() failed.");
            }

            // TODO: (sh) Add actionName to ActionServer.
            var actionServer = new ActionServer<TAction, TGoal, TResult, TFeedback>(
                actionServerHandle,
                acceptedCallback,
                goalCallback,
                cancelCallback);

            _actionServers.Add(actionServer);
            return actionServer;
        }

        private static GoalResponse DefaultGoalCallback<TGoal>(Guid goalId, TGoal goal)
        {
            return GoalResponse.AcceptAndExecute;
        }

        private static CancelResponse DefaultCancelCallback(ActionServerGoalHandle goalHandle)
        {
            return CancelResponse.Reject;
        }

        #region Parameter Handling Passthroughs

        // Note: The parameter API is not thread-safe. Don't call it from
        // another thread while the node is spinning.

        /// <summary>
        /// Declare a parameter with a default value.
        /// If an override for the parameter was passed via command line
        /// arguments or a parameter file (e.g. <c>--ros-args -p name:=value</c>),
        /// the override is used instead of the default value. Overrides are
        /// matched for the fully qualified node name and for <c>/**</c>.
        /// </summary>
        /// <param name="name">The name of the parameter.</param>
        /// <param name="defaultValue">The value to use if there is no override. The kind of this value is the type of the parameter.</param>
        /// <param name="descriptor">
        /// Optional descriptor. The descriptor is copied, its name and type are
        /// overwritten with the name and type of the parameter.
        /// </param>
        /// <returns>The declared parameter with its initial value.</returns>
        /// <exception cref="ArgumentException">The name is null or empty.</exception>
        /// <exception cref="ParameterAlreadyDeclaredException">The parameter was already declared.</exception>
        /// <exception cref="InvalidParameterTypeException">The override has a different type than the parameter.</exception>
        public ParameterRecord DeclareParameter(string name, bool defaultValue, ParameterDescriptor descriptor = null) =>
            _parameterHandler.DeclareParameter(name, defaultValue, descriptor);

        /// <summary>
        /// Declare a parameter with a default value.
        /// If an override for the parameter was passed via command line
        /// arguments or a parameter file (e.g. <c>--ros-args -p name:=value</c>),
        /// the override is used instead of the default value. Overrides are
        /// matched for the fully qualified node name and for <c>/**</c>.
        /// </summary>
        /// <param name="name">The name of the parameter.</param>
        /// <param name="defaultValue">The value to use if there is no override. The kind of this value is the type of the parameter.</param>
        /// <param name="descriptor">
        /// Optional descriptor. The descriptor is copied, its name and type are
        /// overwritten with the name and type of the parameter.
        /// </param>
        /// <returns>The declared parameter with its initial value.</returns>
        /// <exception cref="ArgumentException">The name is null or empty.</exception>
        /// <exception cref="ParameterAlreadyDeclaredException">The parameter was already declared.</exception>
        /// <exception cref="InvalidParameterTypeException">The override has a different type than the parameter.</exception>
        public ParameterRecord DeclareParameter(string name, long defaultValue, ParameterDescriptor descriptor = null) =>
            _parameterHandler.DeclareParameter(name, defaultValue, descriptor);

        /// <summary>
        /// Declare a parameter with a default value.
        /// If an override for the parameter was passed via command line
        /// arguments or a parameter file (e.g. <c>--ros-args -p name:=value</c>),
        /// the override is used instead of the default value. Overrides are
        /// matched for the fully qualified node name and for <c>/**</c>.
        /// </summary>
        /// <param name="name">The name of the parameter.</param>
        /// <param name="defaultValue">The value to use if there is no override. The kind of this value is the type of the parameter.</param>
        /// <param name="descriptor">
        /// Optional descriptor. The descriptor is copied, its name and type are
        /// overwritten with the name and type of the parameter.
        /// </param>
        /// <returns>The declared parameter with its initial value.</returns>
        /// <exception cref="ArgumentException">The name is null or empty.</exception>
        /// <exception cref="ParameterAlreadyDeclaredException">The parameter was already declared.</exception>
        /// <exception cref="InvalidParameterTypeException">The override has a different type than the parameter.</exception>
        public ParameterRecord DeclareParameter(string name, double defaultValue, ParameterDescriptor descriptor = null) =>
            _parameterHandler.DeclareParameter(name, defaultValue, descriptor);

        /// <summary>
        /// Declare a parameter with a default value.
        /// If an override for the parameter was passed via command line
        /// arguments or a parameter file (e.g. <c>--ros-args -p name:=value</c>),
        /// the override is used instead of the default value. Overrides are
        /// matched for the fully qualified node name and for <c>/**</c>.
        /// </summary>
        /// <param name="name">The name of the parameter.</param>
        /// <param name="defaultValue">The value to use if there is no override. The kind of this value is the type of the parameter.</param>
        /// <param name="descriptor">
        /// Optional descriptor. The descriptor is copied, its name and type are
        /// overwritten with the name and type of the parameter.
        /// </param>
        /// <returns>The declared parameter with its initial value.</returns>
        /// <exception cref="ArgumentException">The name is null or empty, or the default value is null.</exception>
        /// <exception cref="ParameterAlreadyDeclaredException">The parameter was already declared.</exception>
        /// <exception cref="InvalidParameterTypeException">The override has a different type than the parameter.</exception>
        public ParameterRecord DeclareParameter(string name, string defaultValue, ParameterDescriptor descriptor = null) =>
            _parameterHandler.DeclareParameter(name, defaultValue, descriptor);

        /// <summary>
        /// Declare a parameter with a default value.
        /// If an override for the parameter was passed via command line
        /// arguments or a parameter file (e.g. <c>--ros-args -p name:=value</c>),
        /// the override is used instead of the default value. Overrides are
        /// matched for the fully qualified node name and for <c>/**</c>.
        /// </summary>
        /// <param name="name">The name of the parameter.</param>
        /// <param name="defaultValue">The value to use if there is no override. The kind of this value is the type of the parameter.</param>
        /// <param name="descriptor">
        /// Optional descriptor. The descriptor is copied, its name and type are
        /// overwritten with the name and type of the parameter.
        /// </param>
        /// <returns>The declared parameter with its initial value.</returns>
        /// <exception cref="ArgumentException">The name is null or empty, or the default value is null.</exception>
        /// <exception cref="ParameterAlreadyDeclaredException">The parameter was already declared.</exception>
        /// <exception cref="InvalidParameterTypeException">The override has a different type than the parameter.</exception>
        public ParameterRecord DeclareParameter(string name, IEnumerable<byte> defaultValue, ParameterDescriptor descriptor = null) =>
            _parameterHandler.DeclareParameter(name, defaultValue, descriptor);

        /// <summary>
        /// Declare a parameter with a default value.
        /// If an override for the parameter was passed via command line
        /// arguments or a parameter file (e.g. <c>--ros-args -p name:=value</c>),
        /// the override is used instead of the default value. Overrides are
        /// matched for the fully qualified node name and for <c>/**</c>.
        /// </summary>
        /// <param name="name">The name of the parameter.</param>
        /// <param name="defaultValue">The value to use if there is no override. The kind of this value is the type of the parameter.</param>
        /// <param name="descriptor">
        /// Optional descriptor. The descriptor is copied, its name and type are
        /// overwritten with the name and type of the parameter.
        /// </param>
        /// <returns>The declared parameter with its initial value.</returns>
        /// <exception cref="ArgumentException">The name is null or empty, or the default value is null.</exception>
        /// <exception cref="ParameterAlreadyDeclaredException">The parameter was already declared.</exception>
        /// <exception cref="InvalidParameterTypeException">The override has a different type than the parameter.</exception>
        public ParameterRecord DeclareParameter(string name, IEnumerable<bool> defaultValue, ParameterDescriptor descriptor = null) =>
            _parameterHandler.DeclareParameter(name, defaultValue, descriptor);

        /// <summary>
        /// Declare a parameter with a default value.
        /// If an override for the parameter was passed via command line
        /// arguments or a parameter file (e.g. <c>--ros-args -p name:=value</c>),
        /// the override is used instead of the default value. Overrides are
        /// matched for the fully qualified node name and for <c>/**</c>.
        /// </summary>
        /// <param name="name">The name of the parameter.</param>
        /// <param name="defaultValue">The value to use if there is no override. The kind of this value is the type of the parameter.</param>
        /// <param name="descriptor">
        /// Optional descriptor. The descriptor is copied, its name and type are
        /// overwritten with the name and type of the parameter.
        /// </param>
        /// <returns>The declared parameter with its initial value.</returns>
        /// <exception cref="ArgumentException">The name is null or empty, or the default value is null.</exception>
        /// <exception cref="ParameterAlreadyDeclaredException">The parameter was already declared.</exception>
        /// <exception cref="InvalidParameterTypeException">The override has a different type than the parameter.</exception>
        public ParameterRecord DeclareParameter(string name, IEnumerable<long> defaultValue, ParameterDescriptor descriptor = null) =>
            _parameterHandler.DeclareParameter(name, defaultValue, descriptor);

        /// <summary>
        /// Declare a parameter with a default value.
        /// If an override for the parameter was passed via command line
        /// arguments or a parameter file (e.g. <c>--ros-args -p name:=value</c>),
        /// the override is used instead of the default value. Overrides are
        /// matched for the fully qualified node name and for <c>/**</c>.
        /// </summary>
        /// <param name="name">The name of the parameter.</param>
        /// <param name="defaultValue">The value to use if there is no override. The kind of this value is the type of the parameter.</param>
        /// <param name="descriptor">
        /// Optional descriptor. The descriptor is copied, its name and type are
        /// overwritten with the name and type of the parameter.
        /// </param>
        /// <returns>The declared parameter with its initial value.</returns>
        /// <exception cref="ArgumentException">The name is null or empty, or the default value is null.</exception>
        /// <exception cref="ParameterAlreadyDeclaredException">The parameter was already declared.</exception>
        /// <exception cref="InvalidParameterTypeException">The override has a different type than the parameter.</exception>
        public ParameterRecord DeclareParameter(string name, IEnumerable<double> defaultValue, ParameterDescriptor descriptor = null) =>
            _parameterHandler.DeclareParameter(name, defaultValue, descriptor);

        /// <summary>
        /// Declare a parameter with a default value.
        /// If an override for the parameter was passed via command line
        /// arguments or a parameter file (e.g. <c>--ros-args -p name:=value</c>),
        /// the override is used instead of the default value. Overrides are
        /// matched for the fully qualified node name and for <c>/**</c>.
        /// </summary>
        /// <param name="name">The name of the parameter.</param>
        /// <param name="defaultValue">The value to use if there is no override. The kind of this value is the type of the parameter.</param>
        /// <param name="descriptor">
        /// Optional descriptor. The descriptor is copied, its name and type are
        /// overwritten with the name and type of the parameter.
        /// </param>
        /// <returns>The declared parameter with its initial value.</returns>
        /// <exception cref="ArgumentException">The name is null or empty, or the default value is null or contains null.</exception>
        /// <exception cref="ParameterAlreadyDeclaredException">The parameter was already declared.</exception>
        /// <exception cref="InvalidParameterTypeException">The override has a different type than the parameter.</exception>
        public ParameterRecord DeclareParameter(string name, IEnumerable<string> defaultValue, ParameterDescriptor descriptor = null) =>
            _parameterHandler.DeclareParameter(name, defaultValue, descriptor);

        /// <summary>
        /// Undeclare a parameter.
        /// </summary>
        /// <exception cref="ParameterNotDeclaredException">The parameter is not declared.</exception>
        /// <exception cref="ParameterImmutableException">The parameter is read-only.</exception>
        public void UndeclareParameter(string name) => _parameterHandler.UndeclareParameter(name);

        /// <summary>
        /// Get the current values of multiple parameters.
        /// </summary>
        /// <exception cref="ParameterNotDeclaredException">One of the parameters is not declared.</exception>
        public IReadOnlyList<ParameterRecord> GetParameters(IEnumerable<string> names) => _parameterHandler.GetParameters(names);

        /// <summary>
        /// Get the current value of a parameter.
        /// </summary>
        /// <exception cref="ParameterNotDeclaredException">The parameter is not declared.</exception>
        public ParameterRecord GetParameter(string name) => _parameterHandler.GetParameter(name);

        /// <summary>
        /// Set multiple parameters one after another.
        /// Each parameter is set independently, see <see cref="SetParameter(ParameterRecord)"/>.
        /// A parameter that can't be set doesn't prevent the others from being set.
        /// </summary>
        /// <exception cref="ArgumentNullException">The parameters are null.</exception>
        /// <exception cref="ArgumentException">The parameters contain null, no parameter was set.</exception>
        /// <exception cref="AggregateException">
        /// Not all parameters could be set. The inner exceptions are the ones
        /// <see cref="SetParameter(ParameterRecord)"/> throws, one for each
        /// failed parameter. All other parameters are set.
        /// </exception>
        public void SetParameters(IEnumerable<ParameterRecord> parameters) =>
            _parameterHandler.SetParameters(parameters);

        /// <summary>
        /// Set multiple parameters at once. Either all or none of the parameters are set.
        /// </summary>
        /// <exception cref="ArgumentNullException">The parameters are null.</exception>
        /// <exception cref="ArgumentException">The parameters contain null.</exception>
        /// <exception cref="ParameterNotDeclaredException">One of the parameters is not declared.</exception>
        /// <exception cref="ParameterImmutableException">One of the parameters is read-only.</exception>
        /// <exception cref="InvalidParameterTypeException">
        /// The kind of a value doesn't match the type of its parameter,
        /// this includes <see cref="ParameterKind.NotSet"/>.
        /// </exception>
        public void SetParametersAtomically(IEnumerable<ParameterRecord> parameters) =>
            _parameterHandler.SetParametersAtomically(parameters);

        /// <summary>
        /// Set a parameter.
        /// Setting the parameter <c>use_sim_time</c> creates or destroys the
        /// subscription to <c>/clock</c>. Don't set it from within a
        /// subscription callback of this node.
        /// </summary>
        /// <exception cref="ArgumentNullException">The parameter is null.</exception>
        /// <exception cref="ParameterNotDeclaredException">The parameter is not declared.</exception>
        /// <exception cref="ParameterImmutableException">The parameter is read-only.</exception>
        /// <exception cref="InvalidParameterTypeException">
        /// The kind of the value doesn't match the type of the parameter,
        /// this includes <see cref="ParameterKind.NotSet"/>.
        /// </exception>
        public void SetParameter(ParameterRecord parameter) => _parameterHandler.SetParameter(parameter);

        /// <summary>
        /// Check if a parameter is declared.
        /// </summary>
        public bool HasParameter(string name) => _parameterHandler.HasParameter(name);

        /// <summary>
        /// List the names of declared parameters, same semantics as the
        /// <c>~/list_parameters</c> service and rclcpp.
        /// </summary>
        /// <param name="prefixes">Only list parameters with one of these prefixes. Empty to list all parameters.</param>
        /// <param name="depth">
        /// The maximum number of separators ('.') in the parameter names relative to the prefix.
        /// <see cref="rcl_interfaces.srv.ListParameters_Request.DEPTH_RECURSIVE"/> (0) means unlimited depth.
        /// </param>
        public ListParametersResult ListParameters(IEnumerable<string> prefixes, int depth) =>
            _parameterHandler.ListParameters(prefixes, depth);

        /// <summary>
        /// Add a callback that gets triggered after parameters are set successfully.
        /// The callback also gets triggered after a parameter is declared.
        /// Callbacks are invoked in order of registration. An exception thrown
        /// by a callback is passed to the caller of the declare or set method
        /// (for <see cref="SetParameters"/> as inner exception of the
        /// <see cref="AggregateException"/>), the parameters are already set
        /// at this point. Don't set parameters
        /// from within the callback, there is no recursion guard like in rclcpp.
        /// </summary>
        /// <param name="callback">The action to be invoked when parameters are set successfully.</param>
        /// <returns>An <see cref="IDisposable"/> that should be disposed to stop listening for changes.</returns>
        public IDisposable AddPostSetParametersCallback(Action<IReadOnlyList<ParameterRecord>> callback) =>
            _parameterHandler.AddPostSetParametersCallback(callback);

        #endregion
    }
}
